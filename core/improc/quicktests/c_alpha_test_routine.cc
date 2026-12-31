/*
 * c_alpha_test_routine.cc
 *
 *  Created on: Jun 26, 2026
 *      Author: amyznikov
 */

#include "c_alpha_test_routine.h"
#include <core/io/c_stdio_file.h>
#include <core/proc/fft.h>
#include <core/proc/morphology.h>
#include <core/proc/morphse.h>
#include <core/proc/tanh.h>
#include <core/ssprintf.h>
#include <core/debug.h>

namespace {

static void computePatchNorm(const cv::Mat1f & patch, double & L1, double & L2)
{
  const cv::Size size = patch.size();
  const int cx = size.width / 2;
  const int cy = size.height / 2;
  const int R = std::min(cx, cy);
  //const double sigma2 = R * R / 25.0; // R = 5 * sigma
  const double sigma2 = R * R / 9.0; // R = 3 * sigma

  double sum_w = 0.0;
  double sum_l1 = 0.0;
  double sum_l2 = 0.0;

  for ( int y = 0; y < size.height; ++y ) {
    const float * srcp = patch[y];
    const double dy = y - cy;

    for ( int x = 0; x < size.width; ++x ) {
      const double dx = x - cx;
      const double r2 = dx * dx + dy * dy;
      const double w = std::exp(-0.5 * r2 / sigma2);
      const double v = std::abs(srcp[x]);
      sum_w += w;
      sum_l1 += w * v;
      sum_l2 += w * v * v;
    }
  }

  L1 = sum_l1 / sum_w;
  L2 = std::sqrt(sum_l2 / sum_w);
}

} // namespace

bool c_alpha_test_routine::serialize(c_config_setting settings, bool save)
{
  if ( base::serialize(settings, save) ) {
    return true;
  }
  return false;
}

void c_alpha_test_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
}

bool c_alpha_test_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
{
  cv::Mat src = image.getMat();
  if ( src.empty() ) {
    return false;
  }

  cv::Rect rc;
  if ( ctlbind_get_roi(&rc) && !rc.empty() ) {
    const cv::Rect bounds(0, 0, src.cols, src.rows);
    rc &= bounds;
    if ( rc.width >= 16 && rc.height >= 16 ) {
      src = src(rc);
    }
  }

  cv::Mat1f patch;
  if ( src.channels() == 1 ) {
    src.convertTo(patch, CV_32F);
  }
  else {
    cv::Mat gray;
    cv::cvtColor(src, gray, cv::COLOR_BGR2GRAY);
    gray.convertTo(patch, CV_32F);
  }

  double L1, L2, L12;
  computePatchNorm(patch, L1, L2);
  L12 = L1 / L2;
  CF_DEBUG("patch: L1=%12.6f L2=%12.6f L12=%12.6f", L1, L2, L12);

  return true;
}
