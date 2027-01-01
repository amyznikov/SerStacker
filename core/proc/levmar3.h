/*
 * levmar3.h
 *
 *  Created on: Nov 16, 2025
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
#ifndef __levmar3_h__
#define __levmar3_h__

#include <opencv2/opencv.hpp>
#include <limits>
#include <core/debug.h>

template<class _Tp = double>
class c_levmar3_solver
{
public:
  struct callback
  {
    /**
     * User Callback for Hessian Matrix (matrix-free Jacobian accumulation)
     *
     * M is number of parameters;
     *
     * Jacobian at point x for parameter Pi :
     *  J(i) = df(x)/dPi
     *
     * MxM symmetric Hessian Matrix
     *  H(i,j) += J(i)*J(j);
     *
     * Mx1 vector v
     *  v(i) += J(i)*(f(x) - y)
     *
     * if valid_points is requested, the compute() must return also the number of pts
     * used to compute residuals to allow correct estimation of final RMSE.
     *
     * Returns sum of squared residuals: rhs = sum((f(x) - y)^2),
     * or < 0 on failure / invalid parameters.
     */
    virtual double compute(const std::vector<_Tp> & params,
        cv::Mat_<_Tp> * H, cv::Mat_<_Tp> * v,
        int * valid_points = nullptr) const = 0;

    virtual ~callback() = default;
  };

  enum STOP_REASON {
    STOP_REASON_UNKNOWN = 0,
    STOP_REASON_CONVERGED_RHS,
    STOP_REASON_CONVERGED_GTOL,
    STOP_REASON_CONVERGED_XTOL,
    STOP_REASON_CONVERGED_FTOL,
    STOP_REASON_BAD_HESSIAN,
    STOP_REASON_BAD_RHS,
    STOP_REASON_BAD_DP,
    STOP_REASON_BAD_LAMBDA,
    STOP_REASON_NO_IMPROVEMENT,
    STOP_REASON_MAX_ITERATIONS,
  };

  c_levmar3_solver() = default;

  c_levmar3_solver(int max_iterations, _Tp eps = (_Tp)(1e-6)) :
      _max_iterations(max_iterations),
      _xtol(eps),
      _ftol(eps),
      _gtol(eps)
  {
  }

  virtual ~c_levmar3_solver() = default;

  void set_max_iterations(int v)
  {
    _max_iterations = v;
  }
  int max_iterations() const
  {
    return _max_iterations;
  }

  void set_xtol(_Tp v)
  {
    _xtol = v;
  }
  _Tp xtol() const
  {
    return _xtol;
  }

  void set_ftol(_Tp v)
  {
    _ftol = v;
  }
  _Tp ftol() const
  {
    return _ftol;
  }

  void set_gtol(_Tp v)
  {
    _gtol = v;
  }
  _Tp gtol() const
  {
    return _gtol;
  }

  // Backward-compatible aliases
  void set_epsx(_Tp v)
  {
    _xtol = v;
  }
  _Tp epsx() const
  {
    return _xtol;
  }

  void set_epsfn(_Tp v)
  {
    _ftol = v;
  }
  _Tp epsfn() const
  {
    return _ftol;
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
  double rhs() const
  {
    return _errfn;
  }
  double rmse() const
  {
    return _rmse;
  }
  double errx() const
  {
    return _errx;
  }

  virtual int run(callback & cb, std::vector<_Tp> & params)
  {
    constexpr double machine_eps = std::numeric_limits<_Tp>::epsilon();
    constexpr double safe_min = std::numeric_limits<_Tp>::min();

    const int M = int(params.size());
    const int max_iterations = std::max(1, _max_iterations);
    const double xtol = _xtol;
    const double ftol = _ftol;
    const double gtol = _gtol;

    double lambda = _initial_lambda;
    double olderr = -1.0;
    double newerr = -1.0;
    double dp = -1.0;
    int valid_points = 0;

    cv::Mat_<_Tp> H, Hp, v, deltap, temp_d;
    std::vector<_Tp> newparams(M);

    _iteration = 0;
    _converged = false;
    _stop_reason = STOP_REASON_UNKNOWN;

    while ( _iteration < max_iterations ) {

      olderr = cb.compute(params, &H, &v, &valid_points);
      if ( olderr < 0.0 || !std::isfinite(olderr) || H.rows != M || H.cols != M || v.rows != M ) {
        _stop_reason = STOP_REASON_BAD_HESSIAN;
        CF_ERROR("c_levmar3_solver: cb.compute() failed: err=%g at iteration %d", olderr, _iteration);
        break;
      }

      if ( olderr <= safe_min ) {
        _converged = true;
        _stop_reason = STOP_REASON_CONVERGED_RHS;
        break;
      }

      H.copyTo(Hp);

      // Check gradient stopping criterion
      if ( gtol > safe_min ) {
        double g_max_rel = 0.0;
        const double norm_e = std::sqrt(olderr);
        for ( int i = 0; i < M; ++i ) {
          const double diag_H = Hp(i, i);
          if ( diag_H > safe_min ) {
            const double rel_g = std::abs(v(i, 0)) / (norm_e * std::sqrt(diag_H));
            g_max_rel = std::max(g_max_rel, rel_g);
          }
        }
        if ( g_max_rel <= gtol ) {
          _converged = true;
          _stop_reason = STOP_REASON_CONVERGED_GTOL;
          break;
        }
      }

      bool step_accepted = false;

      /*
       * Solve normal equation for given Jacobian and lambda
       */
      while ( _iteration++ < max_iterations ) {

        for ( int i = 0; i < M; ++i ) {
          H(i, i) = _Tp((1.0 + lambda) * Hp(i, i));
        }

        if ( !solve_linear_system(H, v, deltap) || deltap.rows != M ) {
          if ( (lambda *= 10.0) > _max_lambda ) {
            _stop_reason = STOP_REASON_BAD_LAMBDA;
            break;
          }
          continue;
        }

        dp = cv::norm(deltap, cv::NORM_INF);
        if ( !std::isfinite(dp) ) {
          _stop_reason = STOP_REASON_BAD_DP;
          CF_ERROR("c_levmar3_solver: BAD dp=%g at iteration %d", dp, _iteration);
          break;
        }

        // OpenCV 5 safe update: newparams = params - update_step_scale * deltap
        const _Tp * dp_ptr = deltap.template ptr<_Tp>();
        for ( int i = 0; i < M; ++i ) {
          newparams[i] = _Tp(params[i] - _update_step_scale * dp_ptr[i]);
        }

        if ( dp <= xtol ) {
          const double test_err = cb.compute(newparams, nullptr, nullptr, &valid_points);
          if ( test_err >= 0.0 && std::isfinite(test_err) && test_err <= olderr ) {
            std::swap(params, newparams);
            olderr = test_err;
          }
          step_accepted = _converged = true;
          _stop_reason = STOP_REASON_CONVERGED_XTOL;
          break;
        }

        newerr = cb.compute(newparams, nullptr, nullptr, &valid_points);
        if ( newerr < 0.0 || !std::isfinite(newerr) ) {
          if ( (lambda *= 10.0) > _max_lambda ) {
            _stop_reason = STOP_REASON_BAD_RHS;
            break;
          }
          continue;
        }

        const double delta_error = olderr - newerr;
        if ( delta_error < 0.0 ) {
          // Reject step: DO NOT overwrite olderr, Increase lambda and retry.
          if ( (lambda *= 10.0) > _max_lambda ) {
            _stop_reason = STOP_REASON_BAD_LAMBDA;
            break;
          }
          continue;
        }

        // Accept step
        step_accepted = true;
        std::swap(params, newparams);

        if ( delta_error <= olderr * ftol ) {
          olderr = newerr;
          _converged = true;
          _stop_reason = STOP_REASON_CONVERGED_FTOL;
          break;
        }

        // Gain ratio rho (Nielsen / Gavin)
        cv::gemm(Hp, deltap, -1.0, v, 2.0, temp_d);
        const double dS = deltap.dot(temp_d);
        const double rho = (std::abs(dS) > machine_eps) ? (delta_error / dS) : delta_error;

        if ( rho > 0.25 && lambda > 1e-7 ) {
          lambda = std::max(1e-7, lambda * 0.2);
        }
        else if ( rho < 0.01 ) {
          lambda *= 10.0;
        }

        olderr = newerr;
        break;
      }

      if ( _converged || _stop_reason != STOP_REASON_UNKNOWN ) {
        break;
      }

      if ( !step_accepted ) {
        _stop_reason = STOP_REASON_NO_IMPROVEMENT;
        break;
      }
    }

    if ( _stop_reason == STOP_REASON_UNKNOWN && _iteration >= max_iterations ) {
      _stop_reason = STOP_REASON_MAX_ITERATIONS;
    }

    _errx = dp;
    _errfn = olderr;
    const int dof = std::max(1, (valid_points > 0 ? valid_points : (M + 1)) - M);
    _rmse = (olderr >= 0.0) ? std::sqrt(olderr / dof) : -1.0;

    return _iteration;
  }

protected:
  bool solve_linear_system(const cv::Mat_<_Tp> & H, const cv::Mat_<_Tp> & v, cv::Mat_<_Tp> & deltap) const
  {
    bool ok = false;
    try {
      if ( !(ok = cv::solve(H, v, deltap, _decomp_type)) ) {
        if ( _decomp_type != cv::DECOMP_SVD ) {
          ok = cv::solve(H, v, deltap, cv::DECOMP_SVD);
        }
      }
    }
    catch ( ... ) {
      ok = false;
    }
    return ok;
  }

protected:
  _Tp _xtol = (_Tp)(1e-6);
  _Tp _ftol = (_Tp)(1e-6);
  _Tp _gtol = (_Tp)(1e-6);
  _Tp _update_step_scale = (_Tp)(1.0);
  _Tp _initial_lambda = (_Tp)(1e-2);
  _Tp _max_lambda = (_Tp)(1e8);

  double _errx = -1.0;
  double _errfn = -1.0;
  double _rmse = -1.0;

  int _max_iterations = 100;
  int _iteration = -1;
  bool _converged = false;
  STOP_REASON _stop_reason = STOP_REASON_UNKNOWN;
  cv::DecompTypes _decomp_type = cv::DECOMP_CHOLESKY;
};

typedef c_levmar3_solver<float> c_levmar3f_solver;
typedef c_levmar3_solver<double> c_levmar3d_solver;

#endif /* __levmar3_h__ */
