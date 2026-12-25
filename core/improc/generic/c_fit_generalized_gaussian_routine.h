/*
 * c_fit_generalized_gaussian_routine.h
 *
 *  Created on: Dec 25, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_fit_generalized_gaussian_routine_h__
#define __c_fit_generalized_gaussian_routine_h__

#include <core/improc/c_image_processor.h>
#include <core/proc/c_ifft_filter_optimizer.h>

class c_fit_generalized_gaussian_routine :
    public c_image_processor_routine
{
public:
  DECLATE_IMAGE_PROCESSOR_CLASS_FACTORY(c_fit_generalized_gaussian_routine,
      "fit_generalized_gaussian", "Estimate optimal inverse Generalized Frequency Gaussian filter parameters for selected ROI");

  enum display_mode {
    DISPLAY_SOURCE = 0,
    DISPLAY_FILTERED,
  };

  bool serialize(c_config_setting settings, bool save) final;
  bool process(cv::InputOutputArray image, cv::InputOutputArray mask = cv::noArray()) final;
  static void getcontrols(c_control_list & ctls, const ctlbind_context & ctx);

protected:
  c_ifft_filter_optimizer _optimizer;
  c_ifft_filter_optimizer_options _opts;
  cv::Mat1f _vlap;
  display_mode _display_mode = DISPLAY_FILTERED;
  double _filter_gain = 8.0;
  double _init_fwhm = 4.0;
  double _init_gamma = 1.5;
  int _channel = -1; // -1: BGR2GRAY, 0..N-1: specific channel
  bool _draw_overlay = false;
};

#endif /* __c_fit_generalized_gaussian_routine_h__ */
