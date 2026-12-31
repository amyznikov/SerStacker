/*
 * c_fit_generalized_gaussian_routine.cc
 *
 *  Created on: Dec 25, 2026
 *      Author: amyznikov
 */

#include "c_fit_generalized_gaussian_routine.h"
#include <core/proc/fft.h>
#include <core/debug.h>

template<>
const c_enum_member* members_of<c_fit_generalized_gaussian_routine::display_mode>()
{
  static const c_enum_member members[] = {
      { c_fit_generalized_gaussian_routine::DISPLAY_SOURCE, "SOURCE", "Keep source image" },
      { c_fit_generalized_gaussian_routine::DISPLAY_FILTERED, "FILTERED", "Preview inverse filter result inside ROI" },
      { c_fit_generalized_gaussian_routine::DISPLAY_SOURCE }
  };
  return members;
}

namespace {

class c_generalized_gaussian_inverse_filter_generator :
    public c_ifft_filter_generator
{
public:
  bool generate_inverse_filter(cv::OutputArray H, const cv::Size & fftSize,
      const std::vector<double> & params, double gain) override
  {
    if ( params.size() != 2 ) {
      CF_ERROR("Bad number of filter parameters: %zu. Must be exactly 2", params.size());
      return false;
    }
    return fftGenerateGeneralizedGaussianFilter(H, fftSize, params[0], params[1], gain, true, false);
  }
};

} // namespace

void c_fit_generalized_gaussian_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
  ctlbind(ctls, "display_mode", ctx(&this_class::_display_mode), "Output mode: SOURCE or FILTERED (preview deconvolution inside ROI)");
  ctlbind(ctls, "filter_gain", ctx(&this_class::_filter_gain), "Target inverse filter gain (> 1) used for preview");
  ctlbind(ctls, "lambda", ctx(&this_class::_opts)(&c_ifft_filter_optimizer_options::lambda), "");
  ctlbind(ctls, "dump_debug_images", ctx(&this_class::_opts)(&c_ifft_filter_optimizer_options::dump_debug_images), "");

  ctlbind(ctls, "init_fwhm", ctx(&this_class::_init_fwhm), "Initial FWHM (pixels, > 0)");
  ctlbind(ctls, "init_gamma", ctx(&this_class::_init_gamma), "Initial shape exponent gamma (2.0 = Gaussian, 1.67 = Kolmogorov, 1.0 = Cauchy)");
  ctlbind(ctls, "channel", ctx(&this_class::_channel), "Channel index to fit (-1 = mean across channels)");
  ctlbind(ctls, "draw_overlay", ctx(&this_class::_draw_overlay), "Draw fitted overlay on output image");

  ctlbind_expandable_group(ctls, "Solver opts", [&, ctx = CTL_CONTEXT(ctx, _opts)]() {
    ctlbind(ctls, "max_iterations", CTL_CONTEXT(ctx, max_iterations), "Maximum Levenberg-Marquardt iterations");
    ctlbind(ctls, "epsx", CTL_CONTEXT(ctx, epsx), "Parameter step convergence tolerance");
    ctlbind(ctls, "epsfn", CTL_CONTEXT(ctx, epsfn), "Objective function convergence tolerance");
    ctlbind(ctls, "gtol", CTL_CONTEXT(ctx, gtol), "Gradient norm convergence tolerance");
    ctlbind(ctls, "initial_lambda", CTL_CONTEXT(ctx, initial_lambda), "Initial Levenberg-Marquardt damping factor");
    ctlbind(ctls, "fd_step", CTL_CONTEXT(ctx, fd_step), "numeric derivative step");
  });
}

bool c_fit_generalized_gaussian_routine::serialize(c_config_setting settings, bool save)
{
  if ( !base::serialize(settings, save) ) {
    return false;
  }

  SERIALIZE_OPTION(settings, save, *this, _display_mode);
  SERIALIZE_OPTION(settings, save, *this, _filter_gain);
  SERIALIZE_OPTION(settings, save, *this, _init_fwhm);
  SERIALIZE_OPTION(settings, save, *this, _init_gamma);
  SERIALIZE_OPTION(settings, save, *this, _channel);
  SERIALIZE_OPTION(settings, save, *this, _draw_overlay);

  SERIALIZE_OPTION(settings, save, _opts, lambda);
  SERIALIZE_OPTION(settings, save, _opts, max_iterations);
  SERIALIZE_OPTION(settings, save, _opts, epsx);
  SERIALIZE_OPTION(settings, save, _opts, epsfn);
  SERIALIZE_OPTION(settings, save, _opts, gtol);
  SERIALIZE_OPTION(settings, save, _opts, initial_lambda);
  SERIALIZE_OPTION(settings, save, _opts, fd_step);

  return true;
}

bool c_fit_generalized_gaussian_routine::process(cv::InputOutputArray image, cv::InputOutputArray /*mask*/)
{
  if ( image.empty() ) {
    return true;
  }

  if ( !std::isfinite(_filter_gain) || _filter_gain <= 1.0 ) {
    CF_ERROR("Invalid filter_gain=%g: must be finite and > 1.0", _filter_gain);
    return false;
  }
  if ( !std::isfinite(_init_fwhm) || _init_fwhm <= 0.0 ) {
    CF_ERROR("Invalid init_fwhm=%g: must be finite and > 0", _init_fwhm);
    return false;
  }
  if ( !std::isfinite(_init_gamma) || _init_gamma <= 0.1 ) {
    CF_ERROR("Invalid init_gamma=%g: must be finite and > 0.1", _init_gamma);
    return false;
  }

  cv::Mat dst = image.getMat();
  if ( _channel < -1 || _channel >= dst.channels() ) {
    CF_ERROR("Invalid channel=%d: image has %d channel(s) (use -1 for channel mean)",
        _channel, dst.channels());
    return false;
  }

  cv::Rect rc;
  if ( !ctlbind_get_roi(&rc) || rc.empty() ) {
    CF_ERROR("No ROI selected");
    return false;
  }

  const cv::Rect bounds(0, 0, dst.cols, dst.rows);
  if ( (rc & bounds) != rc ) {
    CF_ERROR("Selected ROI (%d,%d %dx%d) exceeds image bounds (%dx%d)",
        rc.x, rc.y, rc.width, rc.height, dst.cols, dst.rows);
    return false;
  }
  if ( rc.width < 16 || rc.height < 16 ) {
    CF_ERROR("Selected ROI (%dx%d) is too small: minimum 16x16 pixels required",
        rc.width, rc.height);
    return false;
  }

  cv::Mat patch;
  if ( _channel >= 0 && dst.channels() > 1 ) {
    cv::extractChannel(dst(rc), patch, _channel);
  }
  else {
    patch = dst(rc);
  }

  c_ifft_filter_optimizer_options run_opts = _opts;
  run_opts.min_params = { 0.5, 0.5 };
  run_opts.max_params = { 50.0, 5 };

  c_generalized_gaussian_inverse_filter_generator generator;
  std::vector<double> params = { _init_fwhm, _init_gamma };

  if ( !_optimizer.optimize(patch, &generator, params, _filter_gain, run_opts) ) {
    CF_ERROR("_optimizer.optimize() fails");
    return false;
  }

  CF_DEBUG("OPTIMIZED PARAMS (iters=%d): gain=%g fwhm=%g gamma=%g\n"
      "=======================================\n",
      _optimizer.iterations(), _filter_gain, params[0], params[1]);

  if ( _display_mode == DISPLAY_FILTERED ) {
    const int pad = std::max(8, cvCeil(2.0 * params[0]));
    cv::Rect roirc;
    const cv::Size fftSize = fftGetOptimalSize(rc.size(), cv::Size(pad, pad), &roirc);

    cv::Mat1f H;
    if ( !generator.generate_inverse_filter(H, fftSize, params, _filter_gain) ) {
      CF_ERROR("generator.generate_inverse_filter() fails for preview");
      return false;
    }

    if ( _vlap.size() != fftSize ) {
      if ( !fftGenerateDiscreteLaplacianFilter(_vlap, fftSize, false) ) {
        CF_ERROR("fftGenerateDiscreteLaplacianFilter() fails");
        return false;
      }
    }

    std::vector<cv::Mat> planes;
    cv::split(dst(rc), planes);

    for ( size_t c = 0; c < planes.size(); ++c ) {
      cv::Mat1f plane32f, padded, P_spec, S_spec, restored;
      planes[c].convertTo(plane32f, CV_32F);

      fftCopyMakeBorder(plane32f, padded, fftSize, nullptr, cv::BORDER_REFLECT101);
      fftPPSDecompositionCCS(padded, _vlap, P_spec, S_spec);
      fftMulSpectrumCCS(P_spec, H, P_spec);
      cv::add(P_spec, S_spec, P_spec);
      cv::idft(P_spec, restored, cv::DFT_REAL_OUTPUT | cv::DFT_SCALE);

      restored(roirc).convertTo(planes[c], dst.depth());
    }

    cv::merge(planes, dst(rc));
  }

  if ( _draw_overlay ) {
  }

  return true;
}
