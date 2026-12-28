/*
 * c_fft_gaussian_filter_routine.h
 *
 *  Created on: Jun 11, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_fft_gaussian_filter_routine_h__
#define __c_fft_gaussian_filter_routine_h__

#include <core/improc/c_image_processor.h>

class c_fft_filter_routine :
    public c_image_processor_routine
{
public:
  DECLATE_IMAGE_PROCESSOR_CLASS_FACTORY(c_fft_filter_routine,
      "fft_filter", "");

  enum DISPLAY {
    DISPLAY_SRC_IMAGE,
    DISPLAY_SRC_SPECTRUM_MODULE,
    DISPLAY_SRC_SPECTRUM_PHASE,
    DISPLAY_FILTER_MODULE,
    DISPLAY_FILTERED_SPECTRUM_MODULE,
    DISPLAY_FILTERED_SPECTRUM_PHASE,
    DISPLAY_FILTERED_IMAGE,
  };

  bool serialize(c_config_setting settings, bool save) final;
  bool process(cv::InputOutputArray image, cv::InputOutputArray mask = cv::noArray()) final;
  static void getcontrols(c_control_list & ctls, const ctlbind_context & ctx);

protected:
  void release_cached_resources() final
  {
    _FILTER.release();
    _VLAP.release();
  }

  void parameter_changed() final
  {
    _FILTER.release();
  }

protected:
  DISPLAY _display = DISPLAY_FILTERED_IMAGE;
  bool _ppsDecomposition = true;
  bool _swapQuadrants = true;
  bool _lumaOnly = false;

  bool enable_gaussian = false;
  bool enable_generalized_gaussian = false;
  bool enable_fractional_log_band = false;
  bool enable_exponential = false;
  bool enable_laplacian = false;
  bool enable_moffat = false;
  bool enable_ramp = false;
  bool enable_butterworth = false;
  bool enable_butterband = false;
  bool enable_gaussian_sharp = false;
  bool enable_laplacian_sharp = false;
  //bool enable_laplacian_lpass = false;
  bool enable_drizzle = false;

  struct c_gaussian_filter_opts {
    double sigma = 1;
    double gain = 1;
  } gaussian;

  struct c_generalized_gaussian_filter_opts {
    double fwhm = 3.5;
    double gamma = 1.67;
    double gain = 1;
    bool inverse = false;
  } generalized_gaussian;

  struct c_fractional_log_band_filter_opts {
    double peak_scale = 2.0;
    double order = 1.0;
    double gain = 1.0;
  } fractional_log_band;

  struct c_exponential_filter_opts {
    double lambda = 1;
    double gain = 1;
  } exponential;

  struct c_laplacian_filter_opts {
    double gain = 1;
  } laplacian;

  struct c_moffat_filter_opts {
    double fwhm = 3.5;
    double beta = 2.5;
    double gain = 1;
    bool inverse = false;
  } moffat;

  struct c_ramp_filter_opts {
    double gain = 1;
  } ramp;

  struct c_butterworth_filter_opts {
    double rc = 1;
    double gain = 1;
    int order = 4;
  } butterworth;

  struct c_butterband_filter_opts {
    double grain_size = 2;
    double grain_band = 3;
    double gain = 1;
    int order = 2;
    bool inverse = false;
  } butterband;

  struct c_gaussian_sharp_filter_opts {
    double sigma = 1;
    double gain = 1;
  } gaussian_sharp;

  struct c_laplacian_sharp_filter_opts {
    double gain = 1;
    double bwrc = 1;
    double bworder = 4;
  } laplacian_sharp;

//  struct c_laplacian_lpass_filter_opts {
//    double gain = 1;
//  } laplacian_lpass;

  struct c_drizzle_filter_opts {
    double gain = 1;
    double drizzle_scale = 1.0;
    double drop_size = 1.0;
    bool include_src_aperture = true;
    bool include_acc_aperture = true;
    bool inverse = false;
  } drizzle;


  cv::Mat1f _FILTER;
  cv::Mat1f _VLAP;
};

#endif /* __c_fft_gaussian_filter_routine_h__ */
