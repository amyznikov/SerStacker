/*
 * c_edge_detection_routine.cc
 *
 *  Created on: Dec 22, 2026
 *      Author: amyznikov
 */

#include "c_edge_detection_routine.h"
#include <opencv2/imgproc.hpp>
#include <core/debug.h>

void c_edge_detection_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
  ctlbind(ctls, "threshold1", ctx(&this_class::_threshold1), "First threshold for the hysteresis procedure");
  ctlbind(ctls, "threshold2", ctx(&this_class::_threshold2), "Second threshold for the hysteresis procedure");
  ctlbind(ctls, "apertureSize", ctx(&this_class::_apertureSize), "Aperture size for the Sobel operator (3, 5, or 7)");
  ctlbind(ctls, "L2gradient", ctx(&this_class::_L2gradient), "Use more accurate L2 norm sqrt((dI/dx)^2 + (dI/dy)^2)");
  ctlbind(ctls, "blurSigma", ctx(&this_class::_blurSigma), "Optional Gaussian blur sigma before Canny (0 to disable)");
}

bool c_edge_detection_routine::serialize(c_config_setting settings, bool save)
{
  if( base::serialize(settings, save) ) {
    SERIALIZE_OPTION(settings, save, *this, _threshold1);
    SERIALIZE_OPTION(settings, save, *this, _threshold2);
    SERIALIZE_OPTION(settings, save, *this, _apertureSize);
    SERIALIZE_OPTION(settings, save, *this, _L2gradient);
    SERIALIZE_OPTION(settings, save, *this, _blurSigma);
    return true;
  }
  return false;
}

bool c_edge_detection_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
{
  if ( image.empty() ) {
    return true;
  }

  cv::Mat src = image.getMat();
  cv::Mat gray;

  if ( src.channels() > 1 ) {
    cv::cvtColor(src, gray, cv::COLOR_BGR2GRAY);
  }
  else {
    gray = src;
  }

  if ( gray.depth() != CV_8U ) {
    cv::normalize(gray, gray, 0, 255, cv::NORM_MINMAX, CV_8U, mask);
  }

  if ( _blurSigma > 0 ) {
    cv::GaussianBlur(gray, gray, cv::Size(0, 0), _blurSigma);
  }

  const int apertureSize = std::max(3, std::min(7, _apertureSize | 1));

  cv::Mat edges;
  cv::Canny(gray, edges, _threshold1, _threshold2, apertureSize, _L2gradient);

  if ( !mask.empty() ) {
    edges.setTo(0, ~mask.getMat());
  }

  image.move(edges);
  return true;
}
