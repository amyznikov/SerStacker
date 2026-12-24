/*
 * c_fit_moffat_profile_routine.h
 *
 *  Created on: Dec 23, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_fit_moffat_profile_routine_h__
#define __c_fit_moffat_profile_routine_h__

#include <core/improc/c_image_processor.h>

class c_fit_moffat_profile_routine :
    public c_image_processor_routine
{
public:
  DECLATE_IMAGE_PROCESSOR_CLASS_FACTORY(c_fit_moffat_profile_routine,
      "fit_moffat_profile", "Estimate optimal inverse Moffat filter parameters for selected star ROI");

  enum display_mode {
    DISPLAY_SOURCE = 0,
    DISPLAY_FILTERED,
    DISPLAY_MODEL,
  };

  struct moffat_fit_result {
    double bg = 0.0;
    double bg_std = 0.0;
    double peak = 0.0;
    double x0 = 0.0;
    double y0 = 0.0;

    // Raw L2-fitted PSF parameters
    double meas_fwhm = 0.0;
    double meas_beta = 0.0;

    // Optimal inverse filter parameters for _filter_gain
    double opt_fwhm = 0.0;
    double opt_beta = 0.0;
    double out_fwhm = 0.0;
    double min_undershoot = 0.0;

    double rmse = 0.0;
    int iterations = 0;
    bool converged = false;
  };

  bool serialize(c_config_setting settings, bool save) final;
  bool process(cv::InputOutputArray image, cv::InputOutputArray mask = cv::noArray()) final;
  static void getcontrols(c_control_list & ctls, const ctlbind_context & ctx);

protected:
  display_mode _display_mode = DISPLAY_SOURCE;
  double _filter_gain = 10.0;
  double _init_fwhm = 3.5;
  double _init_beta = 2.5;
  bool _fix_beta = false;
  double _min_snr = 5.0;
  int _max_iterations = 100;
  double _eps = 1e-6;
  int _channel = -1; // -1: average all channels, 0..N-1: specific channel
  int _max_roi_size = 256;
  bool _draw_overlay = false;
};

#endif /* __c_fit_moffat_profile_routine_h__ */
