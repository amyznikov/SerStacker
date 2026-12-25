/*
 * c_ifft_filter_optimizer.h
 *
 *  Created on: Dec 24, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_ifft_filter_optimizer_h__
#define __c_ifft_filter_optimizer_h__

#include <opencv2/opencv.hpp>
#include "levmar.h"

/* interface */
struct c_ifft_filter_generator
{
  virtual ~c_ifft_filter_generator() = default;
  virtual bool generate_inverse_filter(cv::OutputArray H, const cv::Size & fftSize,
      const std::vector<double> & params, double gain) = 0;
};

struct c_ifft_filter_optimizer_options
{
  // Single user control: target star core FWHM (in pixels) after deconvolution.
  // Typical range: 1.5 .. 3.0 px (smaller = sharper deconvolution, larger = gentler).
  double target_fwhm = 2.0;

  // Optional soft parameter bounds set by caller routine (empty = disabled)
  std::vector<double> min_params;
  std::vector<double> max_params;

  // Levenberg-Marquardt solver settings
  int max_iterations = 50;
  double epsx = 1e-4;
  double epsfn = 1e-6;
  double gtol = 1e-6;
  double initial_lambda = 1e-2;
};

class c_ifft_filter_optimizer
{
public:
  c_ifft_filter_optimizer() = default;

  bool optimize(const cv::Mat & blured_image_patch,
      c_ifft_filter_generator * inverse_filter_generator,
      /* IN, OUT */ std::vector<double> & params,
      double gain,
      const c_ifft_filter_optimizer_options & opts = {});

  int iterations() const { return _lm.iterations(); }
  double rmse() const { return _lm.rmse(); }
  c_levmard_solver::STOP_REASON stop_reason() const { return _lm.stop_reason(); }

protected:
  c_levmard_solver _lm;
  cv::Mat1f _vlap;
};

#endif /* __c_ifft_filter_optimizer_h__ */
