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

  enum FILTER {
    FILTER_GAUSSIAN,
    FILTER_EXPONENTIAL,
    FILTER_LAPLACIAN,
    FILTER_RAMP,
    FILTER_BUTTERWORTH,
    FILTER_BUTTERWORTH_BAND,
    FILTER_GAUSSIAN_SHARP,
    FILTER_LAPLACIAN_SHARP,
    FILTER_MOFFAT,
    FILTER_DUAL_MOFFAT
  };

  enum DISPLAY {
    DISPLAY_SRC_IMAGE,
    DISPLAY_SRC_SPECTRUM_MODULE,
    DISPLAY_SRC_SPECTRUM_PHASE,
    DISPLAY_FILTER_MODULE,
    DISPLAY_FILTERED_SPECTRUM_MODULE,
    DISPLAY_FILTERED_SPECTRUM_PHASE,
    DISPLAY_FILTERED_IMAGE,

//    DISPLAY_VLAP,
//    DISPLAY_SRC_SPECTRUM_P_MODULE,
//    DISPLAY_SRC_SPECTRUM_P_PHASE,
//    DISPLAY_SRC_SPECTRUM_S_MODULE,
//    DISPLAY_SRC_SPECTRUM_S_PHASE,
//    DISPLAY_SRC_SPECTRUM_V_MODULE,
//    DISPLAY_SRC_SPECTRUM_V_PHASE,
  };

  bool serialize(c_config_setting settings, bool save) final;
  bool process(cv::InputOutputArray image, cv::InputOutputArray mask = cv::noArray()) final;
  static void getcontrols(c_control_list & ctls, const ctlbind_context & ctx);

protected:
  void parameter_changed() final
  {
    _FILTER.release();
  }
  void state_changed() final
  {
    if ( !_enabled ) {
      _FILTER.release();
      // _VLAP.release();
    }
  }

protected:
  FILTER _filterType = FILTER_GAUSSIAN;
  DISPLAY _display = DISPLAY_FILTERED_IMAGE;
  // bool _ppsDecomposition = false;
  bool _swapQuadrants = true;
  bool _lumaOnly = false;

  struct c_gaussian_filter_opts {
    double sigma = 1;
    double gain = 1;
  } gaussian;

  struct c_exponential_filter_opts {
    double lambda = 1;
    double gain = 1;
  } exponential;

  struct c_laplacian_filter_opts {
    double gain = 1;
  } laplacian;

  struct c_moffat_filter_opts {
    double fwhm = 3.35;
    double beta = 2.5;
    double gain = 1;
    bool inverse = false;
  } moffat;

  struct c_dual_moffat_filter_opts {
    double fwhm = 2.5;
    double beta = 2.5;
    double halo_scale = 2.5;
    double beta2 = 2.5;
    double halo_weight = 0;
    double gain = 5;
    bool inverse = true;
  } dual_moffat;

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
    double gain = 50;
    double bwrc = 1;
    double bworder = 4;
  } laplacian_sharp;

  struct c_laplacian_lpass_filter_opts {
    double gain = 1;
  } laplacian_lpass;

  // cv::Mat1f _VLAP;
  cv::Mat1f _FILTER;
};

#endif /* __c_fft_gaussian_filter_routine_h__ */
