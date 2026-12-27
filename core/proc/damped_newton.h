/*
 * damped_newton.h
 *
 * Scalar functional minimization using Damped Newton (Levenberg-Marquardt style)
 * Styled after c_levmar_solver
 */

#pragma once
#ifndef __damped_newton_h__
#define __damped_newton_h__

#include <opencv2/opencv.hpp>
#include <core/proc/run-loop.h>
#include <core/debug.h>

template<class _Tp>
class c_damped_newton_solver
{
public:
  struct callback
  {
    virtual ~callback() = default;

    // Computes scalar objective value f(params).
    // Optionally computes analytical gradient g (Mx1) and/or Hessian H (MxM).
    virtual bool compute(const std::vector<_Tp> & params, _Tp & fval,
        cv::Mat_<_Tp> * g, bool * have_grad,
        cv::Mat_<_Tp> * H, bool * have_hess) = 0;

    virtual bool allow_parallel() const
    {
      return false;
    }

  };

  enum STOP_REASON
  {
    STOP_REASON_UNKNOW = 0,
    STOP_REASON_CONVERGED_FVAL,
    STOP_REASON_CONVERGED_GTOL,
    STOP_REASON_CONVERGED_DP,
    STOP_REASON_CONVERGED_ERR,
    STOP_REASON_BAD_HESSIAN,
    STOP_REASON_BAD_FVAL,
    STOP_REASON_BAD_DP,
    STOP_REASON_BAD_LAMBDA,
    STOP_REASON_NO_IMPROVEMENT,
    STOP_REASON_MAX_ITERATIONS,
  };

  c_damped_newton_solver() = default;

  c_damped_newton_solver(int max_iterations, _Tp eps = (_Tp) (1e-6)) :
      _max_iterations(max_iterations),
      _epsfn(eps),
      _epsx(eps),
      _gtol(eps)
  {
  }

  virtual ~c_damped_newton_solver() = default;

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

  void set_fd_step(_Tp v)
  {
    _fd_step = v;
  }

  _Tp fd_step() const
  {
    return _fd_step;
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

  _Tp fval() const
  {
    return _fval;
  }

  _Tp errx() const
  {
    return _errx;
  }

  virtual int run(callback & cb, std::vector<_Tp> & params)
  {
    INSTRUMENT_REGION("");

    const int M = (int) params.size();
    if( M <= 0 ) {
      _stop_reason = STOP_REASON_BAD_HESSIAN;
      return (_iteration = 0);
    }

    constexpr double machine_eps = std::numeric_limits<_Tp>::epsilon();
    constexpr double safe_min = std::numeric_limits<_Tp>::min();
    constexpr double min_diag = 1e-6;

    double lambda = _initial_lambda;

    cv::Mat_<_Tp> H, Hp, g, deltap, temp_d;
    std::vector<_Tp> newparams(M);

    const double epsx = _epsx;
    const double epsfn = _epsfn;
    const double gtol = _gtol;
    const int max_iterations = std::max(1, _max_iterations);

    int iteration = 0;
    double dp = -1.0;
    double fval = std::numeric_limits<double>::quiet_NaN();

    _converged = false;
    _stop_reason = STOP_REASON_UNKNOW;

    while (iteration < max_iterations) {

      if( !compute_derivatives(cb, params, fval, g, H) || !std::isfinite(fval) ) {
        _stop_reason = STOP_REASON_BAD_HESSIAN;
        CF_ERROR("compute_derivatives() fails: fval=%g at iteration %d", fval, iteration);
        break;
      }

      H.copyTo(Hp);

      if( gtol > safe_min ) {
        double g_max_rel = 0.0;
        const double f_scale = std::max(1.0, std::abs(fval));
        for( int i = 0; i < M; ++i ) {
          const double diag_H = std::max(std::abs((double) Hp(i, i)), min_diag);
          const double rel_g = std::abs((double) g(i, 0)) / (f_scale * std::sqrt(diag_H));
          g_max_rel = std::max(g_max_rel, rel_g);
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
          const double d = std::max(std::abs((double) Hp(i, i)), min_diag);
          H(i, i) = (_Tp) ((double) Hp(i, i) + lambda * d);
        }

        // Require positive-definite damped Hessian when using Cholesky so step is guaranteed descent
        if( !solve_linear_system(H, g, deltap) || deltap.rows != M ) {
          if( (lambda *= 10.0) > _max_lambda ) {
            _stop_reason = STOP_REASON_BAD_LAMBDA;
            break;
          }
          continue;
        }

        // Verify descent direction: g^T * deltap > 0 (since newparams = params - scale * deltap)
        const double g_dot_dp = g.dot(deltap);
        if( g_dot_dp <= 0.0 ) {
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
          double test_fval = std::numeric_limits<double>::quiet_NaN();
          if( eval_fval(cb, newparams, test_fval) && std::isfinite(test_fval) && test_fval <= fval ) {
            std::swap(params, newparams);
            fval = test_fval;
          }
          step_accepted = _converged = true;
          _stop_reason = STOP_REASON_CONVERGED_DP;
          CF_DEBUG("CONVERGED_DP dp=%g <= epsx=%g at iteration %d", dp, epsx, iteration);
          break;
        }

        double newfval = std::numeric_limits<double>::quiet_NaN();
        if( !eval_fval(cb, newparams, newfval) || !std::isfinite(newfval) ) {
          if( (lambda *= 10.0) > _max_lambda ) {
            CF_ERROR("eval_fval() fails: fval=%g at iteration %d", newfval, iteration);
            _stop_reason = STOP_REASON_BAD_FVAL;
            break;
          }
          continue;
        }

        const double diff = fval - newfval;
        if( diff < 0.0 ) {
          if( (lambda *= 10.0) > _max_lambda ) {
            _stop_reason = STOP_REASON_BAD_LAMBDA;
            break;
          }
          continue;
        }

        step_accepted = true;
        std::swap(params, newparams);
        fval = newfval;

        const double f_scale = std::max(1.0, std::abs(fval));
        if( diff <= f_scale * epsfn ) {
          _converged = true;
          _stop_reason = STOP_REASON_CONVERGED_ERR;
          break;
        }

        // Predicted reduction by quadratic model:
        // m(0) - m(-dp) = g^T * dp - 0.5 * dp^T * Hp * dp
        cv::gemm(Hp, deltap, -0.5, g, 1.0, temp_d);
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
    _fval = (_Tp) fval;

    return (_iteration = iteration);
  }

protected:
  bool solve_linear_system(const cv::Mat_<_Tp> & H, const cv::Mat_<_Tp> & g, cv::Mat_<_Tp> & deltap) const
  {
    bool ok = false;
    try {
      // Note: unlike J^T*J, if Cholesky fails here it means H + lambda*D is not positive definite yet.
      // Let the caller increase lambda rather than falling back to SVD on an indefinite Hessian.
      ok = cv::solve(H, g, deltap, _decomp_type);
    }
    catch( ... ) {
      ok = false;
    }
    return ok;
  }

  static bool eval_fval(callback & cb, const std::vector<_Tp> & params, double & fval_out)
  {
    _Tp f = 0;
    if( !cb.compute(params, f, nullptr, nullptr, nullptr, nullptr) ) {
      return false;
    }
    fval_out = (double) f;
    return true;
  }

  _Tp step_size(_Tp v) const
  {
    // Optimal central finite-difference step for 2nd derivatives is ~ eps^(1/4) (~1e-4 for double, ~2e-2 for float)
    return std::max(_fd_step, _fd_step * std::abs(v));
  }

  bool compute_derivatives(callback & cb, const std::vector<_Tp> & params,
      double & fval_out, cv::Mat_<_Tp> & g, cv::Mat_<_Tp> & H)
  {
    const int M = (int) params.size();
    _Tp f0 = 0;
    bool have_grad = false;
    bool have_hess = false;

    g.create(M, 1);
    H.create(M, M);

    if( !cb.compute(params, f0, &g, &have_grad, &H, &have_hess) ) {
      CF_ERROR("cb.compute() fails");
      return false;
    }

    fval_out = (double) f0;
    if( !std::isfinite(fval_out) ) {
      return false;
    }

    if( have_grad ) {
      if( g.rows != M || g.cols != 1 ) {
        CF_ERROR("c_damped_newton_solver: Invalid grad size %dx%d. Expected 1x%d", g.cols, g.rows, M);
        return false;
      }
    }

    if( have_hess ) {
      if( H.rows != M || H.cols != M ) {
        CF_ERROR("c_damped_newton_solver: Invalid Hess size %dx%d. Expected %dx%d", H.cols, H.rows, M, M);
        return false;
      }
      if( have_grad ) {
        return true;
      }
    }
    const bool use_parallel = cb.allow_parallel() && (M > 1);
    std::vector<_Tp> h(M);
    for( int i = 0; i < M; ++i ) {
      h[i] = step_size(params[i]);
    }
    // 1. Diagonal terms and gradient (2*M evaluations)
    std::atomic failed(false);
    auto eval_diag = [&](int i) {
      if ( failed.load(std::memory_order_relaxed) ) {
        return;
      }
      std::vector<_Tp> P = params;
      const _Tp v = P[i];
      const _Tp hi = h[i];
      _Tp fp = 0, fm = 0;
      P[i] = v + hi;
      if ( !cb.compute(P, fp, nullptr, nullptr, nullptr, nullptr) || !std::isfinite(fp) ) {
        failed.store(true, std::memory_order_relaxed);
        return;
      }
      P[i] = v - hi;
      if ( !cb.compute(P, fm, nullptr, nullptr, nullptr, nullptr) || !std::isfinite(fm) ) {
        failed.store(true, std::memory_order_relaxed);
        return;
      }
      if ( !have_grad ) {
        g(i, 0) = (_Tp)(((double)fp - (double)fm) / (2.0 * (double)hi));
      }
      if ( !have_hess ) {
        H(i, i) = (_Tp)(((double)fp - 2.0 * (double)f0 + (double)fm) / ((double)hi * (double)hi));
      }
    };
    if( !use_parallel ) {
      for( int i = 0; i < M; ++i ) {
        eval_diag(i);
      }
    }
    else {
      parallel_for(0, M, [&](const auto & range) {
        for ( int i = rbegin(range), n = rend(range); i < n; ++i ) {
          eval_diag(i);
        }
      });
    }
    if( failed.load(std::memory_order_acquire) ) {
      CF_ERROR("Compute diagonal Hessian/grad fails");
      return false;
    }
    if( have_hess ) {
      return true;
    }
    // 2. Off-diagonal Hessian terms: 4 * M * (M - 1) / 2 evaluations
    struct index_t
    {
      int i, j;
    };
    std::vector<index_t> index;
    index.reserve((M * (M - 1)) / 2);
    for( int i = 0; i < M; ++i ) {
      for( int j = 0; j < i; ++j ) {
        index.push_back(index_t { i, j });
      }
    }
    auto eval_offdiag = [&](int p) {
      if ( failed.load(std::memory_order_relaxed) ) {
        return;
      }
      const int i = index[p].i;
      const int j = index[p].j;
      std::vector<_Tp> P = params;
      const _Tp vi = P[i];
      const _Tp vj = P[j];
      const _Tp hi = h[i];
      const _Tp hj = h[j];
      _Tp fpp = 0, fpm = 0, fmp = 0, fmm = 0;
      P[i] = vi + hi; P[j] = vj + hj;
      if ( !cb.compute(P, fpp, nullptr, nullptr, nullptr, nullptr) || !std::isfinite(fpp) ) {
        failed.store(true, std::memory_order_relaxed);
        return;
      }
      P[i] = vi + hi; P[j] = vj - hj;
      if ( !cb.compute(P, fpm, nullptr, nullptr, nullptr, nullptr) || !std::isfinite(fpm) ) {
        failed.store(true, std::memory_order_relaxed);
        return;
      }
      P[i] = vi - hi; P[j] = vj + hj;
      if ( !cb.compute(P, fmp, nullptr, nullptr, nullptr, nullptr) || !std::isfinite(fmp) ) {
        failed.store(true, std::memory_order_relaxed);
        return;
      }
      P[i] = vi - hi; P[j] = vj - hj;
      if ( !cb.compute(P, fmm, nullptr, nullptr, nullptr, nullptr) || !std::isfinite(fmm) ) {
        failed.store(true, std::memory_order_relaxed);
        return;
      }
      const double hij = ((double)fpp - (double)fpm - (double)fmp + (double)fmm) / (4.0 * (double)hi * (double)hj);
      H(i, j) = H(j, i) = (_Tp)hij;
    };
    if( !use_parallel ) {
      for( int p = 0; p < (int) index.size(); ++p ) {
        eval_offdiag(p);
      }
    }
    else {
      parallel_loop(0, (int) index.size(), [&](int p) {
        eval_offdiag(p);
      });
    }
    if( failed.load(std::memory_order_acquire) ) {
      CF_ERROR("Compute off-diagonal Hessian fails");
      return false;
    }
    return true;
  }
protected:
  _Tp _epsfn = (_Tp) (1e-6);
  _Tp _epsx = (_Tp) (1e-6);
  _Tp _gtol = (_Tp) (1e-6);
  _Tp _update_step_scale = (_Tp) (1);
  _Tp _initial_lambda = (_Tp) (1e-1);
  _Tp _max_lambda = (_Tp) (1e8);
  _Tp _fd_step = std::is_same<_Tp, float>::value ? (_Tp) (1e-2) : (_Tp) (1e-4);
  _Tp _errx = -1;
  _Tp _fval = 0;
  int _max_iterations = 100;
  int _iteration = -1;
  bool _converged = false;
  STOP_REASON _stop_reason = STOP_REASON_UNKNOW;
  cv::DecompTypes _decomp_type = cv::DECOMP_CHOLESKY;
};

typedef c_damped_newton_solver<float> c_damped_newtonf_solver;
typedef c_damped_newton_solver<double> c_damped_newtond_solver;

#endif /* damped_newton_h */
