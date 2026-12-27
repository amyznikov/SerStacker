/*
 * c_alpha_test_routine.cc
 *
 *  Created on: Jun 26, 2026
 *      Author: amyznikov
 */

#include "c_alpha_test_routine.h"
#include <core/proc/feature2d/planetary-disk-detection.h>
#include <core/proc/estimate_noise.h>
#include <core/proc/morphology.h>
#include <core/proc/gradient.h>
#include <core/proc/fft.h>
#include <core/proc/fast_gaussian_blur.h>
#include <core/proc/histogram-tools.h>
#include <core/proc/downstrike.h>
#include <core/ssprintf.h>
#include <core/proc/inpaint/average_pyramid_inpaint.h>
#include <core/io/c_stdio_file.h>
#include <core/proc/c_linear_regression.h>
#include <core/proc/c_line_estimate.h>
#include <core/proc/run-loop.h>
#include <core/proc/divide.h>
#include <core/readdir.h>
#include <random>
#include <core/io/c_stdio_file.h>
#include <core/proc/divide.h>
#include <core/proc/multiply.h>
#include <core/proc/median.h>


//template<>
//const c_enum_member * members_of<c_alpha_test_routine::DISPLAY>()
//{
//  static const c_enum_member members[] = {
//      { c_alpha_test_routine::DISPLAY_SRC, "SRC", "" },
//      { c_alpha_test_routine::DISPLAY_TOPHAT, "TOPHAT", "" },
//      { c_alpha_test_routine::DISPLAY_TOPMASK, "TOPMASK", "" },
//      { c_alpha_test_routine::DISPLAY_TOPMASK}
//  };
//  return members;
//}

/////////////////////////////////////
namespace {
}

bool c_alpha_test_routine::serialize(c_config_setting settings, bool save)
{
  if( base::serialize(settings, save) ) {
//    SERIALIZE_OPTION(settings, save, *this, _display);
//    serialize_quick_streak_checker_options(settings, save, _opts);
    return true;
  }
  return false;
}

void c_alpha_test_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
//  ctlbind(ctls, "display", CTL_CONTEXT(ctx, _display), "");
//  ctlbind(ctls, CTL_CONTEXT(ctx, _opts));
}

bool c_alpha_test_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
{
  const cv::Rect srcRect(0, 0, image.cols(), image.rows());

  cv::Rect rc;
  if ( !ctlbind_get_roi(&rc) || (rc &= srcRect).empty() ) {
    rc = srcRect;
  }

  cv::Mat src = image.getMat()(rc);
  if ( src.channels() > 1 ) {
    cv::cvtColor(src, src, cv::COLOR_BGR2GRAY);
  }
  if ( src.depth() != CV_32F ) {
    src.convertTo(src, CV_32F);
  }

  const cv::Mat1f img(src);

  if ( img.rows < 3 || img.cols < 3 ) {
    return false;
  }

  cv::Mat1f gx, gy, gradMag;
  cv::Scharr(img, gx, CV_32F, 1, 0);
  cv::Scharr(img, gy, CV_32F, 0, 1);
  cv::magnitude(gx, gy, gradMag);

  const cv::Rect validRc(1, 1, gradMag.cols - 2, gradMag.rows - 2);
  const cv::Mat1f validGrad = gradMag(validRc);
  const cv::Mat1f validWeight = img(validRc);

  double sumW = 0.0;
  double sumWG = 0.0;

  for ( int y = 0; y < validGrad.rows; ++y ) {
    const float * gRow = validGrad.ptr<float>(y);
    const float * wRow = validWeight.ptr<float>(y);
    for ( int x = 0; x < validGrad.cols; ++x ) {
      const double w = std::max(0.0, static_cast<double>(wRow[x]));
      sumW += w;
      sumWG += w * static_cast<double>(gRow[x]);
    }
  }

  if ( sumW <= 1e-12 ) {
    return false;
  }

  const double muW = sumWG / sumW;

  double m2 = 0.0;
  double m3 = 0.0;

  for ( int y = 0; y < validGrad.rows; ++y ) {
    const float * gRow = validGrad.ptr<float>(y);
    const float * wRow = validWeight.ptr<float>(y);
    for ( int x = 0; x < validGrad.cols; ++x ) {
      const double w = std::max(0.0, static_cast<double>(wRow[x]));
      const double d = static_cast<double>(gRow[x]) - muW;
      const double d2 = d * d;
      m2 += w * d2;
      m3 += w * d2 * d;
    }
  }

  m2 /= sumW;
  m3 /= sumW;

  const double sigmaW = std::sqrt(m2);
  const double weightedSkewness = (sigmaW > 1e-12) ? (m3 / (sigmaW * sigmaW * sigmaW)) : 0.0;

  CF_DEBUG("WGS: %g", weightedSkewness);

  return true;
}

//bool c_alpha_test_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
//{
//  const cv::Rect srcRect(0, 0, image.cols(), image.rows());
//
//  cv::Rect rc;
//  if ( !ctlbind_get_roi(&rc) || (rc &= srcRect).empty() ) {
//    rc = srcRect;
//  }
//
//  cv::Mat src = image.getMat()(rc);
//  if ( src.channels() > 1 ) {
//    cv::cvtColor(src, src, cv::COLOR_BGR2GRAY);
//  }
//  if ( src.depth() != CV_32F ) {
//    src.convertTo(src, CV_32F);
//  }
//
//  const cv::Mat1f img(src);
//
//  if ( img.rows < 3 || img.cols < 3 ) {
//    return false;
//  }
//
//  cv::Mat1f gx, gy, gradMag;
//  cv::Scharr(img, gx, CV_32F, 1, 0);
//  cv::Scharr(img, gy, CV_32F, 0, 1);
//  cv::magnitude(gx, gy, gradMag);
//
//  const cv::Mat1f validGrad = gradMag(cv::Rect(1, 1, gradMag.cols - 2, gradMag.rows - 2));
//
//  const double mu = cv::mean(validGrad)[0];
//
//  double m2 = 0.0;
//  double m3 = 0.0;
//  double l1 = 0.0;
//  double l2sq = 0.0;
//  const size_t n = validGrad.total();
//
//  for ( int y = 0; y < validGrad.rows; ++y ) {
//    const float * row = validGrad.ptr<float>(y);
//    for ( int x = 0; x < validGrad.cols; ++x ) {
//      const double g = static_cast<double>(row[x]);
//      l1 += g;
//      l2sq += g * g;
//
//      const double d = g - mu;
//      const double d2 = d * d;
//      m2 += d2;
//      m3 += d2 * d;
//    }
//  }
//
//  m2 /= static_cast<double>(n);
//  m3 /= static_cast<double>(n);
//
//  const double sigma = std::sqrt(m2);
//  const double skewness = (sigma > 1e-12) ? (m3 / (sigma * sigma * sigma)) : 0.0;
//
//  // Нормированная разреженность: L1 / L2 (в фокусе стремится к минимуму)
//  // и Hoyer Sparseness в диапазоне [0..1] (в фокусе стремится к максимуму)
//  const double l2 = std::sqrt(l2sq);
//  const double l1_l2 = (l2 > 1e-12) ? (l1 / l2) : 0.0;
//  const double sqrtN = std::sqrt(static_cast<double>(n));
//  const double hoyer = (l2 > 1e-12 && n > 1) ? ((sqrtN - l1_l2) / (sqrtN - 1.0)) : 0.0;
//
//  CF_DEBUG("GS: %g | L1/L2: %g | Hoyer: %g", skewness, l1_l2, hoyer);
//
//  return true;
//}
