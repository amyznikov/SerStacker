/*
 * levmar.h
 *
 *  Created on: Aug 17, 2024
 *      Author: amyznikov
 *
 * Based on the paper
 *  "The Levenberg-Marquardt algorithm for nonlinear least squares curve-fitting problems"
 *    Henri P. Gavin, Department of Civil and Environmental Engineering Duke University
 *    May 5, 2024
 *
 *  curvefit-pro:
 *    https://standardsapplied.com
 */

#pragma once
#ifndef __levmar_h__
#define __levmar_h__

#include <opencv2/opencv.hpp>
#include <core/proc/run-loop.h>
#include <core/debug.h>

template<class _Tp>
class c_levmar_solver
{
public:
  struct callback
  {
    virtual ~callback() = default;

    virtual bool compute(const std::vector<_Tp> & params, std::vector<_Tp> & rhs,
        cv::Mat_<_Tp> * J, bool * have_jac) = 0;

    virtual bool allow_parallel() const
    {
      return false;
    }

  };

  enum STOP_REASON
  {
    STOP_REASON_UNKNOW = 0,
    STOP_REASON_CONVERGED_RHS,
    STOP_REASON_CONVERGED_GTOL,
    STOP_REASON_CONVERGED_DP,
    STOP_REASON_CONVERGED_ERR,
    STOP_REASON_BAD_HESSIAN,
    STOP_REASON_BAD_RHS,
    STOP_REASON_BAD_DP,
    STOP_REASON_BAD_LAMBDA,
    STOP_REASON_NO_IMPROVEMENT,
    STOP_REASON_MAX_ITERATIONS,
  };

  c_levmar_solver() = default;

  c_levmar_solver(int max_iterations, _Tp eps = (_Tp) (1e-6)) :
      _max_iterations(max_iterations),
      _epsfn(eps),
      _epsx(eps),
      _gtol(eps)
  {
  }

  virtual ~c_levmar_solver() = default;

  void set_max_iterations(int v)
  {
    _max_iterations = v;
  }

  int max_iterations() const
  {
    return _max_iterations;
  }

  void set_epsx(_Tp v)
  {
    _epsx = v;
  }

  _Tp epsx() const
  {
    return _epsx;
  }

  void set_epsfn(_Tp v)
  {
    _epsfn = v;
  }

  _Tp epsfn() const
  {
    return _epsfn;
  }

  void set_gtol(_Tp v)
  {
    _gtol = v;
  }

  _Tp gtol() const
  {
    return _gtol;
  }

  void set_update_step_scale(_Tp v)
  {
    _update_step_scale = v;
  }

  _Tp update_step_scale() const
  {
    return _update_step_scale;
  }

  void set_initial_lambda(_Tp v)
  {
    _initial_lambda = v;
  }

  _Tp initial_lambda() const
  {
    return _initial_lambda;
  }

  void set_max_lambda(_Tp v)
  {
    _max_lambda = v;
  }

  _Tp max_lambda() const
  {
    return _max_lambda;
  }

  void set_decomp_type(cv::DecompTypes v)
  {
    _decomp_type = v;
  }

  cv::DecompTypes decomp_type() const
  {
    return _decomp_type;
  }

  bool converged() const
  {
    return _converged;
  }

  STOP_REASON stop_reason() const
  {
    return _stop_reason;
  }

  int iterations() const
  {
    return _iteration;
  }

  _Tp rmse() const
  {
    return _rmse;
  }

  const std::vector<_Tp>& rhs() const
  {
    return _rhs;
  }

  virtual int run(callback & cb, std::vector<_Tp> & params)
  {
    INSTRUMENT_REGION("");

    const int M = (int) params.size();
    constexpr double machine_eps = std::numeric_limits<_Tp>::epsilon();
    constexpr double safe_min = std::numeric_limits<_Tp>::min();

    double lambda = _initial_lambda;

    cv::Mat_<_Tp> H, Hp, v, deltap, temp_d;
    std::vector<_Tp> newparams(M);

    const double epsx = _epsx;
    const double epsfn = _epsfn;
    const double gtol = _gtol;
    const int max_iterations = std::max(1, _max_iterations);

    int iteration = 0;
    double dp = -1.0;
    double err = -1.0;

    _converged = false;
    _stop_reason = STOP_REASON_UNKNOW;

    while (iteration < max_iterations) {

      if( (err = compute_hessian(cb, params, H, v)) < 0.0 || !std::isfinite(err) ) {
        _stop_reason = STOP_REASON_BAD_HESSIAN;
        CF_ERROR("compute_hessian() fails: err=%g at iteration %d", err, iteration);
        break;
      }

      if( err <= safe_min ) {
        _converged = true;
        _stop_reason = STOP_REASON_CONVERGED_RHS;
        break;
      }

      H.copyTo(Hp);

      if( gtol > safe_min ) {
        double g_max_rel = 0.0;
        const double norm_e = std::sqrt(err);
        for( int i = 0; i < M; ++i ) {
          const double diag_H = Hp(i, i);
          if( diag_H > safe_min ) {
            const double rel_g = std::abs(v(i, 0)) / (norm_e * std::sqrt(diag_H));
            g_max_rel = std::max(g_max_rel, rel_g);
          }
        }
        if( g_max_rel <= gtol ) {
          _converged = true;
          _stop_reason = STOP_REASON_CONVERGED_GTOL;
          break;
        }
      }

      bool step_accepted = false;

      while (iteration++ < max_iterations) {

        for( int i = 0; i < M; ++i ) {
          H(i, i) = (_Tp) ((1.0 + lambda) * Hp(i, i));
        }

        if( !solve_linear_system(H, v, deltap) || deltap.rows != M ) {
          if( (lambda *= 10.0) > _max_lambda ) {
            _stop_reason = STOP_REASON_BAD_LAMBDA;
            break;
          }
          continue;
        }

        dp = cv::norm(deltap, cv::NORM_INF);
        if( !std::isfinite(dp) ) {
          _converged = false;
          _stop_reason = STOP_REASON_BAD_DP;
          CF_ERROR("BAD dp=%g at iteration %d", dp, iteration);
          break;
        }

        const _Tp * dp_ptr = deltap.template ptr<_Tp>();
        for( int i = 0; i < M; ++i ) {
          newparams[i] = (_Tp) (params[i] - _update_step_scale * dp_ptr[i]);
        }

        if( dp <= epsx ) {
          const double test_err = compute_rhs(cb, newparams);
          if( test_err >= 0.0 && std::isfinite(test_err) && test_err <= err ) {
            std::swap(params, newparams);
            err = test_err;
          }
          step_accepted = _converged = true;
          _stop_reason = STOP_REASON_CONVERGED_DP;
          CF_DEBUG("CONVERGED_DP dp=%g <= epsx=%g at iteration %d", dp, epsx, iteration);
          break;
        }

        const double newerr = compute_rhs(cb, newparams);
        if( newerr < 0.0 || !std::isfinite(newerr) ) {
          if( (lambda *= 10.0) > _max_lambda ) {
            CF_ERROR("compute_rhs() fails: err=%g at iteration %d", newerr, iteration);
            _stop_reason = STOP_REASON_BAD_RHS;
            break;
          }
          continue;
        }

        const double diff = err - newerr;
        if( diff < 0.0 ) {
          if( (lambda *= 10.0) > _max_lambda ) {
            _stop_reason = STOP_REASON_BAD_LAMBDA;
            break;
          }
          continue;
        }

        step_accepted = true;
        std::swap(params, newparams);
        err = newerr;

        if( diff <= err * epsfn ) {
          _converged = true;
          _stop_reason = STOP_REASON_CONVERGED_ERR;
          break;
        }

        cv::gemm(Hp, deltap, -1.0, v, 2.0, temp_d);
        const double dS = deltap.dot(temp_d);
        const double rho = (std::abs(dS) > machine_eps) ? (diff / dS) : diff;

        if( rho > 0.25 && lambda > 1e-7 ) {
          lambda = std::max(1e-7, lambda * 0.2);
        }
        else if( rho < 0.01 ) {
          lambda *= 10.0;
        }

        break;
      }

      if( _converged || _stop_reason != STOP_REASON_UNKNOW ) {
        break;
      }

      if( !step_accepted ) {
        _stop_reason = STOP_REASON_NO_IMPROVEMENT;
        break;
      }
    }

    if( _stop_reason == STOP_REASON_UNKNOW && iteration >= max_iterations ) {
      _stop_reason = STOP_REASON_MAX_ITERATIONS;
    }

    _errx = (_Tp) dp;
    _errfn = (_Tp) err;
    const int dof = std::max(1, (int) _rhs.size() - M);
    _rmse = (err >= 0.0) ? (_Tp) std::sqrt(err / dof) : (_Tp) (-1);

    return (_iteration = iteration);
  }
protected:
  bool solve_linear_system(const cv::Mat_<_Tp> & H, const cv::Mat_<_Tp> & v, cv::Mat_<_Tp> & deltap) const
  {
    bool ok = false;
    try {
      if( !(ok = cv::solve(H, v, deltap, _decomp_type)) ) {
        if( _decomp_type != cv::DECOMP_SVD ) {
          ok = cv::solve(H, v, deltap, cv::DECOMP_SVD);
        }
      }
    }
    catch( ... ) {
      ok = false;
    }
    return ok;
  }

  static bool compute(callback & cb, const std::vector<_Tp> & params, std::vector<_Tp> & rhs, cv::Mat_<_Tp> * J)
  {
    bool have_jac = false;

    if( !cb.compute(params, rhs, J, &have_jac) ) {
      CF_ERROR("cb.compute() fails");
      return false;
    }

    if( rhs.size() < params.size() ) {
      CF_ERROR("c_levmar_solver: cb.compute() returns invalid rhs.size=%zu < params.size=%zu",
          rhs.size(), params.size());
      return false;
    }

    if( J ) {

      if( have_jac ) {
        if( J->cols != (int) rhs.size() || J->rows != (int) params.size() ) {
          CF_ERROR("c_levmar_solver: Invalid Jac size %dx%d. Expected size is %zu cols x %zu rows",
              J->cols, J->rows, rhs.size(), params.size());
          return false;
        }
        return true;
      }

      const int M = (int) params.size();
      const size_t rhs_size = rhs.size();
      const bool use_parallel = cb.allow_parallel() && (M > 1);

      J->create(M, (int) rhs_size);

      auto eval_jac_range = [&](int j_begin, int j_end) -> bool {
        std::vector<_Tp> P = params;
        std::vector<_Tp> rhs1, rhs2;

        for ( int j = j_begin; j < j_end; ++j ) {
          const _Tp v = P[j];
          const _Tp delta = std::max((_Tp)(1e-6), (_Tp)(1e-4) * std::abs(v));

          P[j] = v + delta;
          if ( !cb.compute(P, rhs1, nullptr, nullptr) ) {
            CF_ERROR("cb.compute() fails");
            return false;
          }
          if ( rhs1.size() != rhs_size ) {
            CF_ERROR("APP BUG in caller-specified callback: rhs1.size=%zu and rhs.size=%zu not equal",
                rhs1.size(), rhs_size);
            return false;
          }

          P[j] = v - delta;
          if ( !cb.compute(P, rhs2, nullptr, nullptr) ) {
            CF_ERROR("cb.compute() fails");
            return false;
          }
          if ( rhs2.size() != rhs_size ) {
            CF_ERROR("APP BUG in caller-specified callback: rhs2.size=%zu and rhs.size=%zu not equal",
                rhs2.size(), rhs_size);
            return false;
          }

          const _Tp den = (_Tp)(0.5) / delta;
          _Tp * J_row = (*J)[j];
          for ( size_t k = 0; k < rhs_size; ++k ) {
            J_row[k] = den * (rhs1[k] - rhs2[k]);
          }

          P[j] = v;
        }
        return true;
      };

      if( !use_parallel ) {
        if( !eval_jac_range(0, M) ) {
          return false;
        }
      }
      else {
        std::atomic<bool> failed(false);
        parallel_for(0, M, [&](const auto & range) {
          if ( !failed.load(std::memory_order_relaxed) ) {
            if ( !eval_jac_range(rbegin(range), rend(range)) ) {
              failed.store(true, std::memory_order_relaxed);
            }
          }
        });
        if( failed.load(std::memory_order_acquire) ) {
          CF_ERROR("Compute Jac fails");
          return false;
        }
      }
    }

    return true;
  }

  _Tp compute_rhs(callback & cb, std::vector<_Tp> & params)
  {
    if( !compute(cb, params, _rhs, nullptr) ) {
      return (_Tp) (-1);
    }
    return (_Tp) cv::norm(_rhs, cv::NORM_L2SQR);
  }

  double compute_hessian(callback & cb, const std::vector<_Tp> & params, cv::Mat_<_Tp> & H, cv::Mat_<_Tp> & v)
  {
    if( !compute(cb, params, _rhs, &_J) ) {
      CF_ERROR("compute() fails");
      return -1.0;
    }

    const int M = (int) params.size();
    const bool use_parallel = cb.allow_parallel() && (M > 1);

    v.create(M, 1);
    const cv::Mat mrhs = cv::Mat(_rhs).reshape(1, 1);

    if( !use_parallel ) {
      for( int i = 0; i < M; ++i ) {
        v(i, 0) = (_Tp) _J.row(i).dot(mrhs);
      }
    }
    else {
      parallel_for(0, M, [&](const auto & range) {
        for ( int i = rbegin(range), n = rend(range); i < n; ++i ) {
          v(i, 0) = (_Tp)_J.row(i).dot(mrhs);
        }
      });
    }

    H.create(M, M);

    if( !use_parallel ) {
      for( int i = 0; i < M; ++i ) {
        for( int j = 0; j <= i; ++j ) {
          H(i, j) = (_Tp) _J.row(i).dot(_J.row(j));
        }
      }
    }
    else {
      struct index_t
      {
        int i, j;
      };
      std::vector<index_t> index;
      index.reserve((M * (M + 1)) / 2);

      for( int i = 0; i < M; ++i ) {
        for( int j = 0; j <= i; ++j ) {
          index.push_back(index_t { i, j });
        }
      }

      parallel_loop(0, (int) index.size(), [&](int p) {
        const int i = index[p].i;
        const int j = index[p].j;
        H(i, j) = (_Tp)_J.row(i).dot(_J.row(j));
      });
    }

    for( int i = 0; i < M; ++i ) {
      for( int j = i + 1; j < M; ++j ) {
        H(i, j) = H(j, i);
      }
    }

    return cv::norm(_rhs, cv::NORM_L2SQR);
  }

protected:
  std::vector<_Tp> _rhs;
  cv::Mat_<_Tp> _J;
  _Tp _epsfn = (_Tp) (1e-6);
  _Tp _epsx = (_Tp) (1e-6);
  _Tp _gtol = (_Tp) (1e-6);
  _Tp _update_step_scale = (_Tp) (1);
  _Tp _initial_lambda = (_Tp) (1e-1);
  _Tp _max_lambda = (_Tp) (1e8);

  _Tp _errx = -1;
  _Tp _errfn = -1;
  _Tp _rmse = -1;

  int _max_iterations = 100;
  int _iteration = -1;
  bool _converged = false;
  STOP_REASON _stop_reason = STOP_REASON_UNKNOW;
  cv::DecompTypes _decomp_type = cv::DECOMP_CHOLESKY;
};

typedef c_levmar_solver<float> c_levmarf_solver;
typedef c_levmar_solver<double> c_levmard_solver;

#endif /* __levmar_h__ */
