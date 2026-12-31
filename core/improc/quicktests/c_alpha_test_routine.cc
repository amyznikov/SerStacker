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
#include <core/proc/tanh.h>
#include <core/ssprintf.h>
#include <core/debug.h>

namespace {

// The alternating +1 and -1 is embedded into filter to avoid later fftSwapQuadrants()
static bool generateChessFilter(cv::Mat1f & bp, const cv::Size & fftSize)
{
  bp.create(fftSize);

  const uint8_t * filter_base = bp.ptr();
  const size_t filter_stride = bp.step;

  const int cols = fftSize.width;
  const int rows = fftSize.height;

  parallel_for(0, rows, [=](const auto & range) {
    const float v = 1.f / (float(cols) * float(rows));
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      float * __restrict fltp = (float *)(filter_base + y * filter_stride);
      const float start_sign = (y & 1) ? -v : v;
      for ( int x = 0; x < cols; ++x ) {
        fltp[x] = (x & 1) ? -start_sign : start_sign;
      }
    }
  });

  return true;
}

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

    const int cx = _fftSize.width / 2;
    const int cy = _fftSize.height / 2;
    const int rmax = std::min(15, std::min(cx, cy) - 1);
    _acm_center_roi = cv::Rect(cx - rmax, cy - rmax, 2 * rmax + 1, 2 * rmax + 1);

    if ( !fftCopyMakeBorder(patch, _src_image, _fftSize, &_roi, cv::BORDER_REFLECT101) ) {
      CF_ERROR("fftCopyMakeBorder() fails");
      return false;
    }

    if ( _vlap.size() != _fftSize && !fftGenerateDiscreteLaplacianFilter(_vlap, _fftSize, false) ) {
      CF_ERROR("fftGenerateDiscreteLaplacianFilter() fails");
      return false;
    }

    if ( _bp.size() != _fftSize && !generateChessFilter(_bp, _fftSize) ) {
      CF_ERROR("generateChessFilter() fails");
      return false;
    }

    if ( !fftPPSDecompositionCCS(_src_image, _vlap, _src_spec, cv::noArray()) ) {
      CF_ERROR("fftPPSDecompositionCCS(_src_image) fails");
      return false;
    }

    return true;
  }

  bool createACM(double fwhm, double gamma)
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

    morphological_internal_gradient(_restored_image, _grad_image,
        morphse55(), cv::BORDER_REPLICATE);

    tanh(_grad_image, _grad_image, 1e3);
    cv::subtract(_grad_image, cv::mean(_grad_image), _grad_image);

    if ( !fftPPSDecompositionCCS(_grad_image, _vlap, _grad_spec, cv::noArray()) ) {
      CF_ERROR("fftPPSDecompositionCCS(_grad_image) fails");
      return false;
    }

    const double autoCrossEnergy = fftAutoCrossSpectrumWeightedCCS(_grad_spec, _bp, _auto_cross_spec);
    if ( autoCrossEnergy <= 0 ) {
      CF_ERROR("fftAutoCrossSpectrumWeightedCCS() fails");
      return false;
    }

    cv::idft(_auto_cross_spec, _acm, cv::DFT_REAL_OUTPUT);
    cv::multiply(_acm, 1.0 / autoCrossEnergy, _acm);

    return true;
  }

  bool compute(double fwhm, double gamma,
      double & L1, double & L2, double & L12)
  {
    if ( !createACM(fwhm, gamma) ) {
      CF_ERROR("createACM() fails");
      return false;
    }

    const cv::Mat1f acm_roi = _acm; // (_acm_center_roi);

    //    L1 = cv::norm(acm_roi, cv::NORM_L1);
    //    L2 = cv::norm(acm_roi, cv::NORM_L2);
    computePatchNorm(acm_roi, L1, L2);
    L12 = L1 / L2;

    return std::isfinite(L12);
  }

protected:
  c_ifft_filter_generator * _gen = nullptr;
  double _gain = 6.0;
  cv::Rect _roi;
  cv::Rect _acm_center_roi;
  cv::Size _fftSize;
  cv::Mat1f _vlap;
  cv::Mat1f _bp;
  cv::Mat1f _src_image;
  cv::Mat1f _src_spec;
  cv::Mat1f _filter;
  cv::Mat1f _restored_spec;
  cv::Mat1f _restored_image;
  cv::Mat1f _grad_image;
  cv::Mat1f _grad_spec;
  cv::Mat1f _auto_cross_spec;
  cv::Mat1f _acm;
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
  ctlbind(ctls, "dump", CTL_CONTEXT(ctx, _dump));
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

  if ( true ) {
    double L1, L2, L12;
    computePatchNorm(patch, L1, L2);
    L12 = L1 / L2;
    CF_DEBUG("patch: L1=%12.6f L2=%12.6f L12=%12.6f", L1, L2, L12);
  }


  if ( _dump ) {

    constexpr double gain = 6.0;

    c_generalized_gaussian_inverse_filter_generator gen;
    c_l12_evaluator eval;

    if ( !eval.setup(patch, &gen, gain) ) {
      CF_ERROR("eval.setup() fails");
      return false;
    }

    c_stdio_file fp;
    if ( !fp.open("alpha_test.log", "w") ) {
      CF_ERROR("fp.open() fails");
    }
    else {
      fprintf(fp, "I\tfwhm\tgamma\tL1\tL2\tL12\n");
    }

    double best_raw_fwhm = 0.0, best_raw_gamma = 0.0;
    double best_L12 = std::numeric_limits<double>::infinity();

    CF_DEBUG("===== POST-GRADIENT ACM GRID SCAN (patch=%dx%d, gain=%g) =====",
        patch.cols, patch.rows, gain);

    int i = 0;
    for ( double fwhm = 0.5; fwhm <= 8; fwhm += 0.1 ) {
      for ( double gamma = 0.5; gamma <= 5.0; gamma += 0.1 ) {
        ++i;

        double L1 = 0, L2 = 0, L12 = 0;
        if ( !eval.compute(fwhm, gamma, L1, L2, L12) ) {
          continue;
        }

        // CF_DEBUG("i=%d fwhm=%9.3f gamma=%9.3f L1=%12.6f L2=%12.6f L12=%12.6f", i, fwhm, gamma, L1, L2, L12);

        if ( fp.is_open() ) {
          fprintf(fp, "%6d\t%+12.3f\t%+12.3f\t%12.6f\t%12.6f\t%12.6f\n",
              i, fwhm, gamma, L1, L2, L12);
        }

        if ( L12 < best_L12 ) {
          best_L12 = L12;
          best_raw_fwhm = fwhm;
          best_raw_gamma = gamma;
        }
      }
    }

    fp.close();

    CF_DEBUG("===== BEST RAW L12 : fwhm=%.2f gamma=%.2f L12=%.6f =====",
        best_raw_fwhm, best_raw_gamma, best_L12);
  }

  return true;
}
