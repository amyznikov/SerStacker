/*
 * c_ifft_filter_optimizer.cc
 *
 *  Created on: Dec 24, 2026
 *      Author: amyznikov
 */

#include "c_ifft_filter_optimizer.h"
#include "fft.h"
#include <core/debug.h>

namespace {

// Build fixed bandpass mask M_band(rho0) = rho0^2 * exp(-rho0^2) (suppresses DC/nebula and Nyquist noise)
// and target Gaussian power spectrum G_target^2(rho_t) = exp(-2 * rho_t^2) in unshifted layout (DC at 0,0)
static void build_target_spectra_ccs(cv::Mat1f & band_mask, cv::Mat1f & target_power,
    const cv::Size & fftSize, double target_fwhm)
{
  band_mask.create(fftSize);
  target_power.create(fftSize);

  constexpr double kFwhmToSigma = 1.0 / 2.3548200450309493;
  // Fixed analysis band centered around ~1.0 px spatial scale (isolates star cores from nebula & Nyquist noise)
  constexpr double kBandSigma = 1.0;
  const double target_sigma = std::max(0.1, target_fwhm) * kFwhmToSigma;

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int cx = w / 2;
  const int cy = h / 2;

  const double sx0 = (2.0 * CV_PI * kBandSigma) / w;
  const double sy0 = (2.0 * CV_PI * kBandSigma) / h;

  // For spatial Gaussian exp(-r^2 / (2 * sigma^2)), FT magnitude is exp(-0.5 * (sigma * w)^2),
  // so power |G(w)|^2 = exp(-(sigma * w)^2)
  const double sxt = (2.0 * CV_PI * target_sigma) / w;
  const double syt = (2.0 * CV_PI * target_sigma) / h;

  for ( int y = 0; y < h; ++y ) {
    float * brow = band_mask[y];
    float * trow = target_power[y];

    const int fy = (y <= cy) ? y : (h - y);
    const double vy0 = fy * sy0;
    const double vyt = fy * syt;
    const double vy0_2 = vy0 * vy0;
    const double vyt_2 = vyt * vyt;

    for ( int x = 0; x < w; ++x ) {
      const int fx = (x <= cx) ? x : (w - x);
      const double ux0 = fx * sx0;
      const double uxt = fx * sxt;

      const double rho0_2 = ux0 * ux0 + vy0_2;
      const double rhot_2 = uxt * uxt + vyt_2;

      brow[x] = float(rho0_2 * std::exp(-rho0_2));
      trow[x] = float(std::exp(-rhot_2));
    }
  }
}

class c_fft_filter_lm_callback :
    public c_levmard_solver::callback
{
public:
  c_fft_filter_lm_callback() = default;

  bool setup(const cv::Mat1f & patch, c_ifft_filter_generator * gen, double gain,
      const c_ifft_filter_optimizer_options & opts, cv::Mat1f & vlap)
  {
    if ( patch.empty() || !gen ) {
      return false;
    }

    _gen = gen;
    _opts = opts;
    _gain = gain;
    _roi_size = patch.size();
    _fft_size = fftGetOptimalSize(_roi_size);

    cv::Mat1f padded;
    if ( !fftCopyMakeBorder(patch, padded, _fft_size, nullptr, cv::BORDER_REFLECT101) ) {
      return false;
    }

    if ( vlap.size() != _fft_size ) {
      if ( !fftGenerateDiscreteLaplacianFilter(vlap, _fft_size, false) ) {
        return false;
      }
    }

    cv::Mat1f src_spec;
    if ( !fftPPSDecompositionCCS(padded, vlap, src_spec, cv::noArray()) ) {
      return false;
    }

    // Compute source power spectrum |Y(u,v)|^2 in unpacked layout with DC at (0,0)
    if ( !fftSpectrumPowerCCS(src_spec, _src_power, false) ) {
      return false;
    }

    build_target_spectra_ccs(_band_mask, _target_power, _fft_size, opts.target_fwhm);

    // Precompute L2 norm of weighted target spectrum: sqrt(sum((M_band * G_target^2)^2))
    double sum_t2 = 0.0;
    for ( int y = 0; y < _fft_size.height; ++y ) {
      const float * b = _band_mask[y];
      const float * t = _target_power[y];
      for ( int x = 0; x < _fft_size.width; ++x ) {
        const double bt = double(b[x]) * double(t[x]);
        sum_t2 += bt * bt;
      }
    }
    _target_norm = std::sqrt(std::max(sum_t2, 1e-20));

    return true;
  }

  /*
   * Cosine similarity between bandpass-filtered restored power spectrum and target Gaussian power spectrum:
   *
   *   S_cur(w) = P0(w) * W(w; p)^2 * M_band(w)
   *   S_ref(w) = G_target(w)^2 * M_band(w)
   *
   *   J(p) = sum(S_cur * S_ref) / ( sqrt(sum(S_cur^2)) * sqrt(sum(S_ref^2)) )  in [0, 1]
   *   E(p) = (1 - J(p))^2 + w_bounds^2 * sum_i max(0, p_min[i] - p[i], p[i] - p_max[i])^2
   */
  bool compute(const std::vector<double> & params, std::vector<double> & rhs,
      cv::Mat_<double> * /*J*/, bool * have_jac) override
  {
    if ( have_jac ) {
      *have_jac = false;
    }

    if ( !_gen->generate_inverse_filter(_filter, _fft_size, params, _gain) ) {
      CF_ERROR("generate_inverse_filter() fails");
      return false;
    }

    if ( _filter.empty() || _filter.size() != _fft_size ) {
      CF_ERROR("generate_inverse_filter() returned invalid filter size %dx%d (expected %dx%d)",
          _filter.cols, _filter.rows, _fft_size.width, _fft_size.height);
      return false;
    }

    if ( _filter.type() != CV_32FC1 ) {
      CF_ERROR("generate_inverse_filter() returned invalid filter type %d (CV_32FC1 expected)",
          _filter.type());
      return false;
    }

    double dot_st = 0.0;
    double sum_s2 = 0.0;

    for ( int y = 0; y < _fft_size.height; ++y ) {
      const float * p0 = _src_power[y];
      const float * w = _filter[y];
      const float * b = _band_mask[y];
      const float * t = _target_power[y];

      for ( int x = 0; x < _fft_size.width; ++x ) {
        const double w2 = double(w[x]) * double(w[x]);
        const double s_cur = double(p0[x]) * w2 * double(b[x]);
        const double s_ref = double(t[x]) * double(b[x]);
        dot_st += s_cur * s_ref;
        sum_s2 += s_cur * s_cur;
      }
    }

    const double denom = std::sqrt(std::max(sum_s2, 1e-20)) * _target_norm;
    const double cosine_sim = (denom > 1e-20) ? (dot_st / denom) : 0.0;

    const size_t num_bounds = std::max(_opts.min_params.size(), _opts.max_params.size());
    rhs.resize(1 + num_bounds);

    // Term 1: Spectral shape mismatch (0 = exact match to target Gaussian profile, 1 = orthogonal)
    rhs[0] = 100.0 * (1.0 - cosine_sim);

    // Term 2: Internal barrier against non-physical parameter runaway
    static constexpr double kBoundsBarrierWeight = 100.0;
    for ( size_t i = 0; i < num_bounds; ++i ) {
      double penalty = 0.0;
      if ( i < _opts.min_params.size() && params[i] < _opts.min_params[i] ) {
        penalty = _opts.min_params[i] - params[i];
      }
      else if ( i < _opts.max_params.size() && params[i] > _opts.max_params[i] ) {
        penalty = params[i] - _opts.max_params[i];
      }
      rhs[1 + i] = kBoundsBarrierWeight * penalty;
    }

    return true;
  }

protected:
  c_ifft_filter_generator * _gen = nullptr;
  c_ifft_filter_optimizer_options _opts;
  double _gain = 6.0;
  cv::Size _roi_size;
  cv::Size _fft_size;
  cv::Mat1f _src_power;
  cv::Mat1f _band_mask;
  cv::Mat1f _target_power;
  cv::Mat1f _filter;
  double _target_norm = 1.0;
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

  _lm.set_max_iterations(opts.max_iterations);
  _lm.set_epsx(opts.epsx);
  _lm.set_epsfn(opts.epsfn);
  _lm.set_gtol(opts.gtol);
  _lm.set_initial_lambda(opts.initial_lambda);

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

  c_fft_filter_lm_callback cb;
  if ( !cb.setup(cv::Mat1f(gray), inverse_filter_generator, gain, opts, _vlap) ) {
    CF_ERROR("c_fft_filter_lm_callback::setup() fails");
    return false;
  }

  _lm.run(cb, params);

  return _lm.converged() || _lm.iterations() > 0;
}
