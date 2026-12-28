/*
 * c_fft_gaussian_filter_routine.cc
 *
 *  Created on: Jun 11, 2026
 *      Author: amyznikov
 */

#include "c_fft_filter_routine.h"

#include <core/proc/fft.h>
#include <core/ssprintf.h>

template<>
const c_enum_member* members_of<c_fft_filter_routine::DISPLAY>()
{
  static const c_enum_member members[] = {
      { c_fft_filter_routine::DISPLAY_SRC_IMAGE, "SRC_IMAGE", },
      { c_fft_filter_routine::DISPLAY_FILTERED_IMAGE, "FILTERED_IMAGE" },
      { c_fft_filter_routine::DISPLAY_SRC_SPECTRUM_MODULE, "SRC_SPECTRUM_MODULE" },
      { c_fft_filter_routine::DISPLAY_SRC_SPECTRUM_PHASE,  "SRC_SPECTRUM_PHASE" },
      { c_fft_filter_routine::DISPLAY_FILTERED_SPECTRUM_MODULE, "FILTERED_SPECTRUM_MODULE" },
      { c_fft_filter_routine::DISPLAY_FILTERED_SPECTRUM_PHASE,  "FILTERED_SPECTRUM_PHASE" },
      { c_fft_filter_routine::DISPLAY_FILTER_MODULE, "FILTER_MODULE" },
      { c_fft_filter_routine::DISPLAY_FILTERED_IMAGE, },
  };
  return members;
}

void c_fft_filter_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
  ctlbind(ctls, "Display: ", CTL_CONTEXT(ctx, _display), "Select image to display");
  ctlbind(ctls, "ppsDecomposition", CTL_CONTEXT(ctx, _ppsDecomposition), "");
  ctlbind(ctls, "lumaOnly", CTL_CONTEXT(ctx, _lumaOnly), "");
  ctlbind(ctls, "swapQuadrants: ", CTL_CONTEXT(ctx, _swapQuadrants), "swapQuadrants for spectrum displays");

  ctlbind_expandable_group(ctls, "Enabled Filters",[&]() {
    ctlbind(ctls, "gaussian:", CTL_CONTEXT(ctx, enable_gaussian), "");
    ctlbind(ctls, "generalized_gaussian:", CTL_CONTEXT(ctx, enable_generalized_gaussian), "");
    ctlbind(ctls, "fractional_log_band:", CTL_CONTEXT(ctx, enable_fractional_log_band), "");
    ctlbind(ctls, "exponential:", CTL_CONTEXT(ctx, enable_exponential), "");
    ctlbind(ctls, "laplacian:", CTL_CONTEXT(ctx, enable_laplacian), "");
    ctlbind(ctls, "moffat:", CTL_CONTEXT(ctx, enable_moffat), "");
    ctlbind(ctls, "ramp:", CTL_CONTEXT(ctx, enable_ramp), "");
    ctlbind(ctls, "butterworth:", CTL_CONTEXT(ctx, enable_butterworth), "");
    ctlbind(ctls, "butterband:", CTL_CONTEXT(ctx, enable_butterband), "");
    ctlbind(ctls, "gaussian_sharp:", CTL_CONTEXT(ctx, enable_gaussian_sharp), "");
    ctlbind(ctls, "laplacian_sharp:", CTL_CONTEXT(ctx, enable_laplacian_sharp), "");
    //ctlbind(ctls, "laplacian_lpass:", CTL_CONTEXT(ctx, enable_laplacian_lpass), "");
    ctlbind(ctls, "drizzle:", CTL_CONTEXT(ctx, enable_drizzle), "");
  });

  ctlbind_expandable_group(ctls, "Parameters",[&]() {

    ctlbind_expandable_group(ctls, "Gaussian options",
        [&, ctx = CTL_CONTEXT(ctx, gaussian)]() {
          ctlbind(ctls, "sigma [px]: ", CTL_CONTEXT(ctx, sigma), "Gaussian blur sigma");
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
        });

    ctlbind_expandable_group(ctls, "Generalized Gaussian options",
        [&, ctx = CTL_CONTEXT(ctx, generalized_gaussian)]() {
          ctlbind(ctls, "fwhm [px]: ", CTL_CONTEXT(ctx, fwhm), "PSF FWHM size in pixels: H(w) = exp(-((sigma * w)^gamma))");
          ctlbind(ctls, "gamma: ", CTL_CONTEXT(ctx, gamma), "Falloff exponent (2.0 = Gaussian, 1.67 = Kolmogorov, 1.0 = Cauchy)");
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
          ctlbind(ctls, "inverse: ", CTL_CONTEXT(ctx, inverse), "");
        });

    ctlbind_expandable_group(ctls, "Fractional LoG Band options",
        [&, ctx = CTL_CONTEXT(ctx, fractional_log_band)]() {
          ctlbind(ctls, "peak_scale [px]: ", CTL_CONTEXT(ctx, peak_scale), "Characteristic spatial period/scale in pixels where response peaks");
          ctlbind(ctls, "order: ", CTL_CONTEXT(ctx, order), "Filter order alpha (> 0, 1.0 = standard LoG)");
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
        });

    ctlbind_expandable_group(ctls, "Exponential options",
        [&, ctx = CTL_CONTEXT(ctx, exponential)]() {
          ctlbind(ctls, "lambda [px]: ", CTL_CONTEXT(ctx, lambda), "Exponential blur sigma");
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
        });

    ctlbind_expandable_group(ctls, "Laplacian options",
        [&, ctx = CTL_CONTEXT(ctx, laplacian)]() {
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
        });

    ctlbind_expandable_group(ctls, "Moffat options",
        [&, ctx = CTL_CONTEXT(ctx, moffat)]() {
          ctlbind(ctls, "fwhm: ", CTL_CONTEXT(ctx, fwhm), "PSF FWHM size in pixels:  PSF ~ (1 + (r / alpha)^2)^(-beta)");
          ctlbind(ctls, "beta: ", CTL_CONTEXT(ctx, beta), "PSF curvature:  PSF ~ (1 + (r / alpha_space)^2)^(-beta)");
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
          ctlbind(ctls, "inverse: ", CTL_CONTEXT(ctx, inverse), "");
        });

    ctlbind_expandable_group(ctls, "Drizzle options",
        [&, ctx = CTL_CONTEXT(ctx, drizzle)]() {
          ctlbind(ctls, "drizzle_scale: ", CTL_CONTEXT(ctx, drizzle_scale), "");
          ctlbind(ctls, "drop_size: ", CTL_CONTEXT(ctx, drop_size), "");
          ctlbind(ctls, "include_src_aperture: ", CTL_CONTEXT(ctx, include_src_aperture), "");
          ctlbind(ctls, "include_acc_aperture: ", CTL_CONTEXT(ctx, include_acc_aperture), "");
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
          ctlbind(ctls, "inverse: ", CTL_CONTEXT(ctx, inverse), "");
        });

    ctlbind_expandable_group(ctls, "Ramp options",
        [&, ctx = CTL_CONTEXT(ctx, ramp)]() {
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
        });

    ctlbind_expandable_group(ctls, "Butterworth options",
        [&, ctx = CTL_CONTEXT(ctx, butterworth)]() {
          ctlbind(ctls, "rc [pix]: ", CTL_CONTEXT(ctx, rc), "Butterworth cutoff in image space domain:\n FILTER = 1.0 / (1.0 + (r / rc)^(order))");
          ctlbind(ctls, "order: ", CTL_CONTEXT(ctx, order), "Butterworth filter order:\n FILTER = 1.0 / (1.0 + (r / rc)^(order))");
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
        });

    ctlbind_expandable_group(ctls, "ButterBabd options",
        [&, ctx = CTL_CONTEXT(ctx, butterband)]() {
        ctlbind(ctls, "grain_size [px]: ", CTL_CONTEXT(ctx, grain_size), "");
        ctlbind(ctls, "grain_band [px]: ", CTL_CONTEXT(ctx, grain_band), "");
        ctlbind(ctls, "order: ", CTL_CONTEXT(ctx, order), "");
        ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
        ctlbind(ctls, "inverse: ", CTL_CONTEXT(ctx, inverse), "");
        });

    ctlbind_expandable_group(ctls, "Gaussian sharp options",
        [&, ctx = CTL_CONTEXT(ctx, gaussian_sharp)]() {
          ctlbind(ctls, "sigma [px]: ", CTL_CONTEXT(ctx, sigma), "Gaussian unsharp sigma in image space domain");
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
        });

    ctlbind_expandable_group(ctls, "Laplacian sharp options",
        [&, ctx = CTL_CONTEXT(ctx, laplacian_sharp )]() {
          ctlbind(ctls, "gain: ", CTL_CONTEXT(ctx, gain), "");
          ctlbind(ctls, "bwrc: ", CTL_CONTEXT(ctx, bwrc), "Butterworth cutoff");
          ctlbind(ctls, "bworder: ", CTL_CONTEXT(ctx, bworder), "Butterworth order");
        });
  });
}

bool c_fft_filter_routine::serialize(c_config_setting settings, bool save)
{
  if( base::serialize(settings, save) ) {

    SERIALIZE_OPTION(settings, save, *this, _display);
    SERIALIZE_OPTION(settings, save, *this, _lumaOnly);
    SERIALIZE_OPTION(settings, save, *this, _swapQuadrants);
    SERIALIZE_OPTION(settings, save, *this, _ppsDecomposition);

    if ( auto group = SERIALIZE_GROUP(settings, save, "EnabedFilters")) {
      SERIALIZE_OPTION(group, save, *this, enable_gaussian);
      SERIALIZE_OPTION(group, save, *this, enable_generalized_gaussian);
      SERIALIZE_OPTION(group, save, *this, enable_fractional_log_band);
      SERIALIZE_OPTION(group, save, *this, enable_exponential);
      SERIALIZE_OPTION(group, save, *this, enable_laplacian);
      SERIALIZE_OPTION(group, save, *this, enable_moffat);
      SERIALIZE_OPTION(group, save, *this, enable_ramp);
      SERIALIZE_OPTION(group, save, *this, enable_butterworth);
      SERIALIZE_OPTION(group, save, *this, enable_butterband);
      SERIALIZE_OPTION(group, save, *this, enable_gaussian_sharp);
      SERIALIZE_OPTION(group, save, *this, enable_laplacian_sharp);
      // SERIALIZE_OPTION(group, save, *this, enable_laplacian_lpass);
      SERIALIZE_OPTION(group, save, *this, enable_drizzle);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "GaussianFilter")) {
      SERIALIZE_OPTION(group, save, gaussian, sigma);
      SERIALIZE_OPTION(group, save, gaussian, gain);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "GeneralizedGaussianFilter")) {
      SERIALIZE_OPTION(group, save, generalized_gaussian, fwhm);
      SERIALIZE_OPTION(group, save, generalized_gaussian, gamma);
      SERIALIZE_OPTION(group, save, generalized_gaussian, gain);
      SERIALIZE_OPTION(group, save, generalized_gaussian, inverse);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "FractionalLoGBandFilter")) {
      SERIALIZE_OPTION(group, save, fractional_log_band, peak_scale);
      SERIALIZE_OPTION(group, save, fractional_log_band, order);
      SERIALIZE_OPTION(group, save, fractional_log_band, gain);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "ExponentialFilter")) {
      SERIALIZE_OPTION(group, save, exponential, lambda);
      SERIALIZE_OPTION(group, save, exponential, gain);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "LaplacianFilter")) {
      SERIALIZE_OPTION(group, save, laplacian, gain);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "MoffatFilter")) {
      SERIALIZE_OPTION(group, save, moffat, fwhm);
      SERIALIZE_OPTION(group, save, moffat, beta);
      SERIALIZE_OPTION(group, save, moffat, gain);
      SERIALIZE_OPTION(group, save, moffat, inverse);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "GradientFilter")) {
      SERIALIZE_OPTION(group, save, ramp, gain);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "ButterworthFilter")) {
      SERIALIZE_OPTION(group, save, butterworth, rc);
      SERIALIZE_OPTION(group, save, butterworth, order);
      SERIALIZE_OPTION(group, save, butterworth, gain);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "ButterBandFilter")) {
      SERIALIZE_OPTION(group, save, butterband, grain_size);
      SERIALIZE_OPTION(group, save, butterband, grain_band);
      SERIALIZE_OPTION(group, save, butterband, order);
      SERIALIZE_OPTION(group, save, butterband, gain);
      SERIALIZE_OPTION(group, save, butterband, inverse);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "GaussianSharpFilter")) {
      SERIALIZE_OPTION(group, save, gaussian_sharp, sigma);
      SERIALIZE_OPTION(group, save, gaussian_sharp, gain);
    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "LaplacianSharpFilter")) {
      SERIALIZE_OPTION(group, save, laplacian_sharp, gain);
      SERIALIZE_OPTION(group, save, laplacian_sharp, bwrc);
      SERIALIZE_OPTION(group, save, laplacian_sharp, bworder);
    }

//    if ( auto group = SERIALIZE_GROUP(settings, save, "LaplacianLpassFilter")) {
//      SERIALIZE_OPTION(group, save, laplacian_lpass, gain);
//    }

    if ( auto group = SERIALIZE_GROUP(settings, save, "DrizzleFilter")) {
      SERIALIZE_OPTION(group, save, drizzle, gain);
      SERIALIZE_OPTION(group, save, drizzle, drizzle_scale);
      SERIALIZE_OPTION(group, save, drizzle, drop_size);
      SERIALIZE_OPTION(group, save, drizzle, include_src_aperture);
      SERIALIZE_OPTION(group, save, drizzle, include_acc_aperture);
      SERIALIZE_OPTION(group, save, drizzle, inverse);
    }

    return true;
  }
  return false;
}

static void updateFilter(cv::Mat & dst, const cv::Mat src)
{
  if ( dst.size() != src.size() ) {
    src.copyTo(dst);
  }
  else {
    cv::multiply(src, dst, dst);
  }
}

bool c_fft_filter_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
{
  if ( _display == DISPLAY_SRC_IMAGE ) {
    return true; // No processing requested
  }

  cv::Rect rc;
  const cv::Mat src = image.getMat();
  const int cn = image.channels();

  const cv::Size fftSize = fftGetOptimalSize(src.size(), cv::Size(), &rc);

  if ( _ppsDecomposition && _VLAP.size() != fftSize ) {
    fftGenerateDiscreteLaplacianFilter(_VLAP, fftSize, false);
  }

  if ( _FILTER.size() != fftSize ) {
    cv::Mat F;

    if ( enable_gaussian ) {
      fftGenerateGaussianFilter(F, fftSize, gaussian.sigma, gaussian.gain, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_generalized_gaussian ) {
      fftGenerateGeneralizedGaussianFilter(F, fftSize, generalized_gaussian.fwhm,
          generalized_gaussian.gamma, generalized_gaussian.gain, generalized_gaussian.inverse, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_fractional_log_band ) {
      fftGenerateFractionalLoGBandFilter(F, fftSize, fractional_log_band.peak_scale,
          fractional_log_band.order, fractional_log_band.gain, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_exponential ) {
      fftGenerateExponentialFilter(F, fftSize, exponential.lambda, exponential.gain, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_laplacian ) {
      fftGenerateLaplacianFilter(F, fftSize, laplacian.gain, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_moffat ) {
      fftGenerateMoffatFilter(F, fftSize, moffat.fwhm, moffat.beta, moffat.gain, moffat.inverse, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_ramp ) {
      fftGenerateRampFilter(F, fftSize, ramp.gain, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_butterworth ) {
      fftGenerateButterworthFilter(F, fftSize, butterworth.rc, butterworth.order, butterworth.gain, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_butterband ) {
      fftGenerateButterworthBandFilter(F, fftSize, butterband.grain_size, butterband.grain_band,
          butterband.order, butterband.gain, butterband.inverse, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_gaussian_sharp ) {
      fftGenerateGaussianUnsharpFilter(F, fftSize, gaussian_sharp.sigma, gaussian_sharp.gain, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_laplacian_sharp ) {
      fftGenerateLaplacianUnsharpFilter(F, fftSize, laplacian_sharp.gain,
          laplacian_sharp.bwrc, laplacian_sharp.bworder, false);
      updateFilter(_FILTER, F);
    }
    if ( enable_drizzle ) {
      fftGenerateDrizzleFilter(F, fftSize, drizzle.drizzle_scale, drizzle.drop_size,
          drizzle.include_src_aperture, drizzle.include_acc_aperture,
          drizzle.gain, drizzle.inverse,
          false);
      updateFilter(_FILTER, F);
    }
  }

  if ( _FILTER.empty() ) {
    CF_ERROR("No filters enabled");
    return true;
  }

  if ( _display == DISPLAY_FILTER_MODULE ) {
    if ( _swapQuadrants ) {
      fftSwapQuadrants(_FILTER, image);
    }
    else {
      image.assign(_FILTER);
    }
    mask.release();
    return true;
  }

  std::vector<cv::Mat> real_channels(cn);

  if ( _lumaOnly && cn == 3 ) {
    cv::Mat tmp;
    cv::cvtColor(src, tmp, cv::COLOR_BGR2YCrCb);
    cv::split(tmp, real_channels);
  }
  else {
    cv::split(src, real_channels);
  }

  const int cnmax = _lumaOnly ? 1 : cn;

  std::vector<cv::Mat> work_channels(cnmax);
  std::vector<cv::Mat> ccs_channels(cnmax);
  std::vector<cv::Mat> smooth_channels;

  for ( int i = 0; i < cnmax; ++i ) {
    fftCopyMakeBorder(real_channels[i], work_channels[i], fftSize);
    work_channels[i].convertTo(work_channels[i], CV_32F);
  }

  if ( _ppsDecomposition ) {
    fftPPSDecompositionCCSPlanes(work_channels, _VLAP, ccs_channels, smooth_channels);
  }
  else {
    for ( int i = 0; i < cnmax; ++i ) {
      cv::dft(work_channels[i], ccs_channels[i], cv::DFT_REAL_OUTPUT);
    }
  }

  switch ( _display ) {
    case DISPLAY_SRC_SPECTRUM_MODULE: {
      std::vector<cv::Mat> planes(cnmax);
      for ( int i = 0; i < cnmax; ++i ) {
        fftSpectrumMagnitudeCCS(ccs_channels[i], planes[i], _swapQuadrants);
      }
      if ( cnmax == 1 ) {
        image.move(planes[0]);
      }
      else {
        cv::merge(planes, image);
      }
      mask.release();
      return true;
    }

    case DISPLAY_SRC_SPECTRUM_PHASE: {
      std::vector<cv::Mat> planes(cnmax);
      cv::Mat2f polar;
      for ( int i = 0; i < cnmax; ++i ) {
        fftSpectrumToPolarCCS(ccs_channels[i], polar, _swapQuadrants);
        cv::extractChannel(polar, planes[i], 1);
      }
      if ( cnmax == 1 ) {
        image.move(planes[0]);
      }
      else {
        cv::merge(planes, image);
      }
      mask.release();
      return true;
    }

    default:
      break;
  }

  const float h0 = _FILTER(0, 0);

  for ( int i = 0; i < cnmax; ++i ) {
    const float src_dc = ccs_channels[i].at<float>(0, 0);

    fftMulSpectrumCCS(ccs_channels[i], _FILTER, ccs_channels[i]);

    if ( _ppsDecomposition && h0 != 0.0f ) {
      cv::scaleAdd(smooth_channels[i], h0, ccs_channels[i], ccs_channels[i]);
    }

    if ( _display == DISPLAY_FILTERED_SPECTRUM_MODULE ) {
      fftSpectrumMagnitudeCCS(ccs_channels[i], real_channels[i], _swapQuadrants);
      continue;
    }

    if ( _display == DISPLAY_FILTERED_SPECTRUM_PHASE ) {
      cv::Mat2f polar;
      fftSpectrumToPolarCCS(ccs_channels[i], polar, _swapQuadrants);
      cv::extractChannel(polar, real_channels[i], 1);
      continue;
    }

    // DISPLAY_FILTERED_IMAGE
    cv::idft(ccs_channels[i], real_channels[i], cv::DFT_SCALE | cv::DFT_REAL_OUTPUT);
    if ( !rc.empty() ) {
      real_channels[i] = real_channels[i](rc);
    }
  }

  if ( _lumaOnly && cn == 3 ) {
    if ( _display != DISPLAY_FILTERED_IMAGE ) {
      image.assign(real_channels[0]);
    }
    else {
      cv::merge(real_channels, image);
      cv::cvtColor(image, image, cv::COLOR_YCrCb2BGR);
    }
  }
  else {
    cv::merge(real_channels, image);
  }

  if ( _display != DISPLAY_FILTERED_IMAGE ) {
    mask.release();
  }

  return true;
}
