/*
 * c_ifft_filter_optimizer.cc
 *
 *  Created on: Dec 24, 2026
 *      Author: amyznikov
 */

#include "c_ifft_filter_optimizer.h"
#include "fft.h"
#include <core/debug.h>
#include <cmath>
#include <vector>
#include <algorithm>

namespace {

inline double smooth_pos(double x, double eps = 1e-6)
{
  return 0.5 * (x + std::sqrt(x * x + eps * eps));
}

// Bandpass filter F(u,v) = rho^4 * exp(-rho^2) with embedded (-1)^(x+y) sign alternation
// (targets ~1 px structures and centers DC in idft without fftSwapQuadrants)
static void generateAcfBandpassFilter(cv::Mat1f & dst, const cv::Size & fftSize, double gsigma = 1.0)
{
  dst.create(fftSize);
  const int cols = fftSize.width;
  const int rows = fftSize.height;

  const double ilambda_x = (2.0 * M_PI * gsigma) / cols;
  const double ilambda_y = (2.0 * M_PI * gsigma) / rows;
  const float ilambda_x2 = float(ilambda_x * ilambda_x);
  const float ilambda_y2 = float(ilambda_y * ilambda_y);

  for ( int y = 0; y < rows; ++y ) {
    float * fltp = dst[y];
    const int fy = (y > rows / 2) ? (rows - y) : y;
    const float v2 = float(fy * fy) * ilambda_y2;

    for ( int x = 0; x < cols; ++x ) {
      const int fx = (x > cols / 2) ? (cols - x) : x;
      const int sign = ((x + y) & 1) ? -1 : 1;
      const float u2 = float(fx * fx) * ilambda_x2;
      const float rho2 = u2 + v2;
      fltp[x] = sign * rho2 * rho2 * std::exp(-rho2);
    }
  }

  const double l1 = cv::norm(dst, cv::NORM_L1);
  if ( l1 > 0.0 ) {
    cv::multiply(dst, 1.0 / l1, dst);
  }
}

class c_fft_filter_dn_callback :
    public c_damped_newtond_solver::callback
{
public:
  c_fft_filter_dn_callback() = default;

  bool setup(const cv::Mat1f & patch, c_ifft_filter_generator * gen, double gain,
      const c_ifft_filter_optimizer_options & opts, cv::Mat1f & vlap)
  {
    if ( patch.empty() || !gen ) {
      return false;
    }

    _gen = gen;
    _opts = opts;
    _gain = gain;

    _fft_size = fftGetOptimalSize(patch.size(), cv::Size(0, 0), &_roi, true);
    if ( _fft_size.width < 16 || _fft_size.height < 16 ) {
      CF_ERROR("c_fft_filter_dn_callback::setup(): patch too small (%dx%d)", _fft_size.width, _fft_size.height);
      return false;
    }

    if ( !fftCopyMakeBorder(patch, _padded, _fft_size, &_roi, cv::BORDER_REFLECT101) ) {
      CF_ERROR("fftCopyMakeBorder() fails");
      return false;
    }

    if ( vlap.size() != _fft_size && !fftGenerateDiscreteLaplacianFilter(vlap, _fft_size, false) ) {
      CF_ERROR("fftGenerateDiscreteLaplacianFilter() fails");
      return false;
    }

    // Periodic + Smooth decomposition removes boundary discontinuities cleanly
    if ( !fftPPSDecompositionCCS(_padded, vlap, _src_spec, cv::noArray()) ) {
      CF_ERROR("fftPPSDecompositionCCS() fails");
      return false;
    }

    generateAcfBandpassFilter(_bandpass_filter, _fft_size, 1.0);

    return true;
  }

  bool compute(const std::vector<double> & params, double & fval,
      cv::Mat_<double> * /*g*/, bool * have_grad,
      cv::Mat_<double> * /*H*/, bool * have_hess) override
  {
    if ( have_grad ) {
      *have_grad = false;
    }
    if ( have_hess ) {
      *have_hess = false;
    }

    if ( !_gen->generate_inverse_filter(_filter, _fft_size, params, _gain) ) {
      return false;
    }

    if ( !fftMulSpectrumCCS(_src_spec, _filter, _filtered_spec) ) {
      return false;
    }

    const double cross_energy =
        fftAutoCrossSpectrumWeightedCCS(_filtered_spec, _bandpass_filter, _auto_cross_spec);
    if ( cross_energy <= 1e-24 ) {
      return false;
    }

    cv::idft(_auto_cross_spec, _acf, cv::DFT_REAL_OUTPUT);

    const int rows = _acf.rows;
    const int cols = _acf.cols;
    const int cx = cols / 2;
    const int cy = rows / 2;
    const int max_r = std::min({ 7, cx - 1, cy - 1 });

    // Normalize ACF by cross_energy so peak at (cx, cy) is ~1.0 (scale-invariant)
    const double inv_norm = 1.0 / cross_energy;
    const double eps_smooth = 1e-4;

    double sum_pos_w = 0.0;
    double sum_pos_wr2 = 0.0;
    double sum_pos_e2 = 0.0;
    double sum_neg_e2 = 0.0;

    for ( int dy = -max_r; dy <= max_r; ++dy ) {
      const float * row = _acf[cy + dy];
      const double dy2 = dy * dy;

      for ( int dx = -max_r; dx <= max_r; ++dx ) {
        if ( dx == 0 && dy == 0 ) {
          // Exclude zero lag: uncorrelated white noise amplified by inverse filter lives strictly at (0,0)
          continue;
        }

        const double r2 = dx * dx + dy2;
        if ( r2 > max_r * max_r ) {
          continue;
        }

        const double v = (double)row[cx + dx] * inv_norm;

        // Positive lobe -> measures effective core radius^2
        const double vp = smooth_pos(v, eps_smooth);
        sum_pos_w += vp;
        sum_pos_wr2 += vp * r2;
        sum_pos_e2 += vp * vp;

        // Negative moat (undershoot around central ACF peak) -> measures oversharpening/ringing
        if ( r2 >= 2.0 ) {
          const double vn = smooth_pos(-v, eps_smooth);
          sum_neg_e2 += vn * vn;
        }
      }
    }

    if ( sum_pos_w <= 1e-12 || sum_pos_e2 <= 1e-24 ) {
      return false;
    }

    const double core_r2 = sum_pos_wr2 / sum_pos_w;
    const double ring_ratio = sum_neg_e2 / sum_pos_e2;

    // Balance between compact ACF core and negative undershoot moat
    constexpr double ring_penalty_weight = 25.0;
    double obj = std::log(std::max(core_r2, 1e-6)) + ring_penalty_weight * ring_ratio;

    // Soft parameter bounds penalty
    constexpr double bound_penalty_weight = 100.0;
    if ( _opts.min_params.size() == params.size() ) {
      for ( size_t i = 0; i < params.size(); ++i ) {
        if ( params[i] < _opts.min_params[i] ) {
          const double d = _opts.min_params[i] - params[i];
          obj += bound_penalty_weight * d * d;
        }
      }
    }
    if ( _opts.max_params.size() == params.size() ) {
      for ( size_t i = 0; i < params.size(); ++i ) {
        if ( params[i] > _opts.max_params[i] ) {
          const double d = params[i] - _opts.max_params[i];
          obj += bound_penalty_weight * d * d;
        }
      }
    }

    fval = obj;
    return std::isfinite(fval);
  }

protected:
  c_ifft_filter_generator * _gen = nullptr;
  c_ifft_filter_optimizer_options _opts;
  double _gain = 6.0;
  cv::Rect _roi;
  cv::Size _fft_size;
  cv::Mat1f _padded;
  cv::Mat1f _src_spec;
  cv::Mat1f _bandpass_filter;
  cv::Mat1f _filtered_spec;
  cv::Mat1f _auto_cross_spec;
  cv::Mat1f _filter;
  cv::Mat1f _acf;
};

} // namespace

bool c_ifft_filter_optimizer::optimize(const cv::Mat & blured_image_patch,
    c_ifft_filter_generator * inverse_filter_generator,
    std::vector<double> & params,
    double gain,
    const c_ifft_filter_optimizer_options & opts)
{
  if ( blured_image_patch.empty() || !inverse_filter_generator || params.empty() ) {
    CF_ERROR("Bad input: blured_image_patch.empty()=%d inverse_filter_generator=%p params.empty()=%d",
        blured_image_patch.empty(), (void*)inverse_filter_generator, params.empty());
    return false;
  }

  _solver.set_max_iterations(opts.max_iterations);
  _solver.set_epsx(opts.epsx);
  _solver.set_epsfn(opts.epsfn);
  _solver.set_gtol(opts.gtol);
  _solver.set_initial_lambda(opts.initial_lambda);
  _solver.set_fd_step(std::max(opts.fd_step, 1e-2));

  cv::Mat gray;
  if ( blured_image_patch.channels() == 1 ) {
    gray = blured_image_patch;
  }
  else {
    cv::cvtColor(blured_image_patch, gray, cv::COLOR_BGR2GRAY);
  }

  if ( gray.depth() != CV_32F ) {
    gray.convertTo(gray, CV_32F);
  }

  c_fft_filter_dn_callback cb;
  if ( !cb.setup(cv::Mat1f(gray), inverse_filter_generator, gain, opts, _vlap) ) {
    CF_ERROR("c_fft_filter_dn_callback::setup() fails");
    return false;
  }

  _solver.run(cb, params);

  CF_DEBUG("DN done: converged=%d stop=%d iters=%d fval=%g",
      _solver.converged(), (int)_solver.stop_reason(), _solver.iterations(), _solver.fval());

  return _solver.converged() || _solver.iterations() > 0;
}
