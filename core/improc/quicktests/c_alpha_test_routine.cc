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
#include <core/proc/c_ifft_filter_optimizer.h>
#include <core/ssprintf.h>
#include <core/debug.h>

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

class c_l12_evaluator
{
public:
  bool setup(const cv::Mat1f & patch, c_ifft_filter_generator * gen, double gain)
  {
    if ( patch.empty() || !gen ) {
      return false;
    }

    _gen = gen;
    _gain = gain;

    _fftSize = fftGetOptimalSize(patch.size(), cv::Size(0, 0), &_roi, true);
    if ( _fftSize.width < 16 || _fftSize.height < 16 ) {
      CF_ERROR("c_l12_evaluator::setup(): patch too small (%dx%d)", _fftSize.width, _fftSize.height);
      return false;
    }

    if ( !fftCopyMakeBorder(patch, _src_image, _fftSize, &_roi, cv::BORDER_REFLECT101) ) {
      CF_ERROR("fftCopyMakeBorder() fails");
      return false;
    }

    if ( _vlap.size() != _fftSize && !fftGenerateDiscreteLaplacianFilter(_vlap, _fftSize, false) ) {
      CF_ERROR("fftGenerateDiscreteLaplacianFilter() fails");
      return false;
    }

//    morphological_internal_gradient(_src_image, _src_image,
//        morphse33(), cv::BORDER_REPLICATE);

    if ( !fftPPSDecompositionCCS(_src_image, _vlap, _src_spec, cv::noArray()) ) {
      CF_ERROR("fftPPSDecompositionCCS() fails");
      return false;
    }

    return true;
  }

  bool compute(double fwhm, double gamma, double & L1, double & L2, double & L12)
  {
    const std::vector<double> params = { fwhm, gamma };

    if ( !_gen->generate_inverse_filter(_filter, _fftSize, params, _gain) ) {
      CF_ERROR("generate_inverse_filter() fails");
      return false;
    }

    if ( !fftMulSpectrumCCS(_src_spec, _filter, _restored_spec) ) {
      CF_ERROR("fftMulSpectrumCCS() fails");
      return false;
    }

    cv::idft(_restored_spec, _restored_image, cv::DFT_REAL_OUTPUT | cv::DFT_SCALE);

//    morphological_internal_gradient(_restored_image, _restored_image,
//        morphse33(), cv::BORDER_REPLICATE);

    L1 = cv::norm(_restored_image, cv::NORM_L1);
    L2 = cv::norm(_restored_image, cv::NORM_L2);
    L12 = (L2 > 0) ? (L1 / L2) : 0.0;

    return std::isfinite(L12);
  }

protected:
  c_ifft_filter_generator * _gen = nullptr;
  double _gain = 8.0;
  cv::Rect _roi;
  cv::Size _fftSize;
  cv::Mat1f _vlap;
  cv::Mat1f _src_image;
  cv::Mat1f _src_spec;
  cv::Mat1f _filter;
  cv::Mat1f _restored_spec;
  cv::Mat1f _restored_image;
};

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
  // no controls defined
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

  constexpr double gain = 8.0;
  c_generalized_gaussian_inverse_filter_generator gen;
  c_l12_evaluator eval;

  if ( !eval.setup(patch, &gen, gain) ) {
    CF_ERROR("eval.setup() fails");
    return false;
  }

  c_stdio_file fp;
//  if ( !fp.open("alpha_test.log", "w") ) {
//    CF_ERROR("fp.open() fails");
//  }
//  else {
//    fprintf(fp, "I\tfwhm\tgamma\tL1\tL2\tL12\n");
//  }


  double best_fwhm = 0.0;
  double best_gamma = 0.0;
  double best_L12 = std::numeric_limits<double>::infinity();

  CF_DEBUG("===== L1/L2 GRID SCAN (patch=%dx%d, gain=%g) =====", patch.cols, patch.rows, gain);

  int i = 0;
  for ( double fwhm = 0.5; fwhm <= 10.0; fwhm += 0.1 ) {
    for ( double gamma = 0.5; gamma <= 5.0; gamma += 0.1 ) {
      ++i;

      double L1 = 0, L2 = 0, L12 = 0;
      if ( !eval.compute(fwhm, gamma, L1, L2, L12) ) {
        continue;
      }

      if ( fp.is_open() ) {
        fprintf(fp, "%6d\t%+12.3f\t%+12.3f\t%12.6f\t%12.6f\t%12.6f\n", i,
            fwhm, gamma, L1, L2, L12);
      }

      //      CF_DEBUG("fwhm=%5.2f  gamma=%4.2f  ->  L1=%12.4f  L2=%10.4f  L1/L2=%12.6f",
      //          fwhm, gamma, L1, L2, L12);

      if ( L12 < best_L12 ) {
        best_L12 = L12;
        best_fwhm = fwhm;
        best_gamma = gamma;
      }
    }
  }

  fp.close();

  CF_DEBUG("===== BEST: fwhm=%.2f gamma=%.2f L1/L2=%.6f =====",
      best_fwhm, best_gamma, best_L12);

  return true;
}
