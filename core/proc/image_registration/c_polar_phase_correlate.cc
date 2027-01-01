/*
 * c_fft_polar_phase_correlate.cc
 *
 *  Created on: Oct 17, 2026
 *      Author: amyznikov
 *
 *
 */

#include "c_polar_phase_correlate.h"
#include <core/proc/run-loop.h>
#include <core/proc/fft.h>
#include <core/proc/divide.h>
#include <core/proc/multiply.h>
#include <core/proc/asinh.h>
#include <core/proc/tanh.h>
#include <core/proc/morphse.h>
#include <core/ssprintf.h>
#include <core/debug.h>

#if (CV_VERSION_MAJOR >= 5)
# include <opencv2/geometry.hpp>
#endif

static int getOptimalFFTSizeDown(int size)
{
  int sopt = cv::getOptimalDFTSize(size);
  while ( sopt > 0 && ((sopt > size) || (sopt & 0x1)) ) {
    sopt = cv::getOptimalDFTSize(--size);
  }
  return sopt;
}

//static void normalizeMedianMAD(cv::InputArray _src, cv::OutputArray dst, double drc, cv::InputArray mask = cv::noArray())
//{
//  const cv::Mat src = _src.getMat();
//  const int cn = src.channels();
//
//  if (_src.depth() != CV_32F) {
//    _src.copyTo(dst);
//    return;
//  }
//
//  const int step_y = 8;
//  const int step_x = 8;
//  std::vector<float> samples;
//  samples.reserve((src.rows / step_y) * (src.cols / step_x));
//
//  const cv::Mat msk = mask.empty() ? cv::Mat() : mask.getMat();
//  const uint8_t* const msk_base = msk.ptr();
//  const size_t msk_stride = msk.step;
//
//  const uint8_t* const src_base = src.ptr();
//  const size_t src_stride = src.step;
//
//  for (int y = 0; y < src.rows; y += step_y) {
//    const float* srcp = (const float*)(src_base + y * src_stride);
//    const uint8_t* mskp = msk.empty() ? nullptr : (msk_base + y * msk_stride);
//
//    for (int x = 0; x < src.cols; x += step_x) {
//      if (mskp && !mskp[x]) {
//        continue;
//      }
//      samples.push_back(srcp[x * cn]);
//    }
//  }
//
//  if (samples.empty()) {
//    _src.copyTo(dst);
//    return;
//  }
//
//  const size_t mid_idx = samples.size() / 2;
//  std::nth_element(samples.begin(), samples.begin() + mid_idx, samples.end());
//  const float median = samples[mid_idx];
//  for (float & v : samples) {
//    v = std::abs(v - median);
//  }
//
//  // median of absolute deviations in O(N) time
//  std::nth_element(samples.begin(), samples.begin() + mid_idx, samples.end());
//  const float mad = samples[mid_idx];
//
//  CF_DEBUG("Median: %g, MAD: %g, Samples: %zu", median, mad, samples.size());
//
//  // Scaling factor 1.4826 for normal distribution
//  const float scale = mad > std::numeric_limits<float>::min() ? 1.0f / (1.4826f * mad) : 1.0f;
//  if ( std::abs(drc) > std::numeric_limits<float>::epsilon()) {
//    tanh(src, dst, scale * drc, -median * scale * drc);
//  }
//  else {
//    src.convertTo(dst, dst.fixedType() ? dst.depth() : src.depth(), scale, -median * scale);
//  }
//}

static bool normalizeMeanStdev(cv::InputArray _src, cv::OutputArray _dst, double drc, cv::InputArray mask = cv::noArray())
{
  if (_src.depth() != CV_32F) {
    CF_ERROR("Bad input image : CV_32FC1 expected");
    return false;
  }

  cv::Mat1f src;
  cv::Mat1b msk;
  cv::Scalar mv, sv;

  if( !mask.empty() ) {
    if( mask.depth() == CV_8U ) {
      msk = mask.getMat();
    }
    else {
      cv::compare(mask, 0, msk, cv::CMP_GT);
    }
  }

  if ( !(std::abs(drc) > std::numeric_limits<float>::epsilon()) ) {
    src = _src.getMat();
  }
  else {
    cv::meanStdDev(_src, mv, sv, msk);
    // CF_DEBUG("RAW: Mean: %g Stdev: %g", mv[0], sv[0]);
    tanh(_src, src, drc / sv[0], -mv[0] * drc / sv[0]);
  }


  cv::meanStdDev(src, mv, sv, msk);

  const double m = mv[0];
  const double s = sv[0];
  const double alpha = 1. / s;
  const double beta = -m / s;

  // CF_DEBUG("Mean: %g Stdev: %g", m, s);
  src.convertTo(_dst, _dst.fixedType() ? _dst.depth() : src.depth(), alpha, beta);
  return true;
}

namespace {

#if 1
struct c_acm2logpolar_reducer
{
  const cv::Mat1f & acm;
  cv::Mat1f acmplr;
  cv::Mat1f cntr;
  cv::Size acmSize;
  float cx, cy;
  float rscale, rmin_offset, tscale;
  int nRadii, nAngles;

  c_acm2logpolar_reducer(const cv::Mat1f & _acm, cv::Size _lpSize, cv::Size _acmSize,
      float _cx, float _cy, float _rscale, float _rmin_offset, float _tscale,
      int _nRadii, int _nAngles) :
      acm(_acm), acmSize(_acmSize), cx(_cx), cy(_cy), rscale(_rscale),
      rmin_offset(_rmin_offset), tscale(_tscale), nRadii(_nRadii), nAngles(_nAngles)
  {
    acmplr.create(_lpSize);
    acmplr.setTo(0);
    cntr.create(_lpSize);
    cntr.setTo(0);
  }

  c_acm2logpolar_reducer(c_acm2logpolar_reducer & other, cv_reduction_splitter) :
      acm(other.acm), acmSize(other.acmSize), cx(other.cx), cy(other.cy),
      rscale(other.rscale), rmin_offset(other.rmin_offset), tscale(other.tscale),
      nRadii(other.nRadii), nAngles(other.nAngles)
  {
    acmplr.create(other.acmplr.size());
    acmplr.setTo(0);
    cntr.create(other.cntr.size());
    cntr.setTo(0);
  }

  template<typename RangeType>
  void operator()(const RangeType & range)
  {
    const uint8_t * const src_base = acm.ptr();
    const size_t src_stride = acm.step;

    uint8_t * const acmplr_base = acmplr.ptr();
    const size_t acmplr_stride = acmplr.step;

    uint8_t * const cntr_base = cntr.ptr();
    const size_t cntr_stride = cntr.step;

    const int y_end = rend(range);
    for( int y = rbegin(range); y < y_end; ++y ) {

      const float * srcp = (const float * )(src_base + y * src_stride);
      const float dy = y - cy;
      const float dy2 = dy * dy;

      const int xbeg = (y < acmSize.height / 2) ? 0 : acmSize.width / 2;
      for( int x = xbeg; x < acmSize.width; ++x ) {

        const float dx = x - cx;
        const float dx2 = dx * dx;
        const float r2 = dx2 + dy2;

        if ( r2 <= 0.f ) {
          continue;
        }

        // ln(r) = 0.5 * ln(r^2)
        const float r = 0.5f * std::log(r2) * rscale - rmin_offset;

        if ( r < 0 || r >= float(nRadii - 1) ) {
          continue;
        }

        const float t = std::atan2(-dy, dx) * tscale;
        const int r0 = int(r);
        const int r1 = r0 + 1;
        const int t0 = int(t);
        const int t1 = t0 + 1 < nAngles ? t0 + 1 : 0;
        const float dr = r - float(r0);
        const float dt = t - float(t0);

        const float w00 = (1.f - dt) * (1.f - dr);
        const float w10 = dt * (1.f - dr);
        const float w01 = (1.f - dt) * dr;
        const float w11 = dt * dr;

        const float val = srcp[x];

        float * __restrict acmplr_t0 = (float*) (acmplr_base + t0 * acmplr_stride);
        float * __restrict acmplr_t1 = (float*) (acmplr_base + t1 * acmplr_stride);

        float * __restrict cntr_t0   = (float*) (cntr_base + t0 * cntr_stride);
        float * __restrict cntr_t1   = (float*) (cntr_base + t1 * cntr_stride);

        acmplr_t0[r0] += val * w00;   cntr_t0[r0] += w00;
        acmplr_t1[r0] += val * w10;   cntr_t1[r0] += w10;
        acmplr_t0[r1] += val * w01;   cntr_t0[r1] += w01;
        acmplr_t1[r1] += val * w11;   cntr_t1[r1] += w11;
      }
    }
  }

  void join(const c_acm2logpolar_reducer & other)
  {
    cv::add(this->acmplr, other.acmplr, this->acmplr);
    cv::add(this->cntr, other.cntr, this->cntr);
  }
};

static void acm2plr(const cv::Mat1f & acm, cv::Mat1f & acmplr, int nAngles)
{
  INSTRUMENT_REGION("");

  const cv::Size acmSize = acm.size();
  const float cx = acmSize.width / 2.f;
  const float cy = acmSize.height / 2.f;

  const float rmin = float(std::max(16.0, std::ceil(nAngles / CV_PI)));
  const float rmax = std::max(acmSize.width, acmSize.height) / 2.f;
  const float rmax_inscribed = std::min(acmSize.width, acmSize.height) / 2;
  if (rmax <= rmin ) {
    CF_ERROR("BAD rmax=%g <= rmin=%g", rmax, rmin);
    acmplr.release();
    return;
  }

  const float log_range = std::log(rmax) - std::log(rmin);
  const float r_mid = std::sqrt(rmin * rmax_inscribed);
  const int nRadii = getOptimalFFTSizeDown(cvRound(1.f + 0.75f * r_mid * log_range));

  const float tscale = float(nAngles / CV_PI);
  const float rscale = float(nRadii - 1) / log_range;
  const float rmin_offset = std::log(rmin) * rscale;

  const cv::Size lpSize(nRadii, nAngles);

  c_acm2logpolar_reducer reducer(acm, lpSize, acmSize, cx, cy, rscale, rmin_offset, tscale, nRadii, nAngles);

  parallel_reduce(0, acmSize.height / 2 + 1, reducer);
  divideImages(reducer.acmplr, reducer.cntr, acmplr);
}

#else
struct c_acm2polar_reducer
{
  const cv::Mat1f & acm;
  cv::Mat1f acmplr;
  cv::Mat1f cntr;
  cv::Size acmSize;
  float cx, cy;
  float rscale2, rmin_offset, tscale;
  int nRadii, nAngles;

  c_acm2polar_reducer(const cv::Mat1f & _acm, cv::Size _lpSize, cv::Size _acmSize,
      float _cx, float _cy, float _rscale2, float _rmin_offset, float _tscale,
      int _nRadii, int _nAngles) :
      acm(_acm), acmSize(_acmSize), cx(_cx), cy(_cy), rscale2(_rscale2),
      rmin_offset(_rmin_offset), tscale(_tscale), nRadii(_nRadii), nAngles(_nAngles)
  {
    acmplr.create(_lpSize);
    acmplr.setTo(0);
    cntr.create(_lpSize);
    cntr.setTo(0);
  }

  c_acm2polar_reducer(c_acm2polar_reducer & other, cv_reduction_splitter) :
      acm(other.acm), acmSize(other.acmSize), cx(other.cx), cy(other.cy),
      rscale2(other.rscale2), rmin_offset(other.rmin_offset), tscale(other.tscale),
      nRadii(other.nRadii), nAngles(other.nAngles)
  {
    acmplr.create(other.acmplr.size());
    acmplr.setTo(0);
    cntr.create(other.cntr.size());
    cntr.setTo(0);
  }

  template<typename RangeType>
  void operator()(const RangeType & range)
  {
    const uint8_t * const src_base = acm.ptr();
    const size_t src_stride = acm.step;

    uint8_t * const acmplr_base = acmplr.ptr();
    const size_t acmplr_stride = acmplr.step;

    uint8_t * const cntr_base = cntr.ptr();
    const size_t cntr_stride = cntr.step;

    const int y_end = rend(range);
    for( int y = rbegin(range); y < y_end; ++y ) {

      const float * srcp = (const float * )(src_base + y * src_stride);
      const float dy = y - cy;
      const float dy2 = dy * dy;

      const int xbeg = (y < acmSize.height / 2) ? 0 : acmSize.width / 2;
      for( int x = xbeg; x < acmSize.width; ++x ) {

        const float dx = x - cx;
        const float dx2 = dx * dx;
        const float r = std::sqrt(std::sqrt(dx2 + dy2)) * rscale2 - rmin_offset;
        if ( r < 0 || r >= float(nRadii - 1) ) {
          continue;
        }

        const float t = std::atan2(-dy, dx) * tscale;
        const int r0 = int(r);
        const int r1 = r0 + 1;
        const int t0 = int(t);
        const int t1 = t0 + 1 < nAngles ? t0 + 1 : 0;
        const float dr = r - float(r0);
        const float dt = t - float(t0);

        const float w00 = (1.f - dt) * (1.f - dr);
        const float w10 = dt * (1.f - dr);
        const float w01 = (1.f - dt) * dr;
        const float w11 = dt * dr;

        const float val = srcp[x];

        float * __restrict acmplr_t0 = (float*) (acmplr_base + t0 * acmplr_stride);
        float * __restrict acmplr_t1 = (float*) (acmplr_base + t1 * acmplr_stride);

        float * __restrict cntr_t0   = (float*) (cntr_base + t0 * cntr_stride);
        float * __restrict cntr_t1   = (float*) (cntr_base + t1 * cntr_stride);

        acmplr_t0[r0] += val * w00;   cntr_t0[r0] += w00;
        acmplr_t1[r0] += val * w10;   cntr_t1[r0] += w10;
        acmplr_t0[r1] += val * w01;   cntr_t0[r1] += w01;
        acmplr_t1[r1] += val * w11;   cntr_t1[r1] += w11;
      }
    }
  }

  void join(const c_acm2polar_reducer & other)
  {
    cv::add(this->acmplr, other.acmplr, this->acmplr);
    cv::add(this->cntr, other.cntr, this->cntr);
  }
};

// Convert (central-symmetric) auto-correlation map to polar map for limited radius range
// Forward mapping is used to account deposit from all of the input ACM pixels.
static void acm2plr(const cv::Mat1f & acm, cv::Mat1f & acmplr, int nAngles)
{
  INSTRUMENT_REGION("");

  const cv::Size acmSize = acm.size();
  const float cx = acmSize.width / 2;
  const float cy = acmSize.height / 2;

  const int rmin = (int) (2 * nAngles / (3 * CV_PI));
  const int rmax = std::max(acmSize.width, acmSize.height) / 2;

  const float diff_sqrt = std::sqrt(float(rmax)) - std::sqrt(float(rmin));
  const float mscale = (diff_sqrt > 0.01f) ? ((float(rmax) * rmax) / (4.f * diff_sqrt * diff_sqrt)) : 1.f;

  const int sqrt_rmin = std::sqrt(rmin * mscale);
  const int sqrt_rmax = std::sqrt(rmax * mscale);
  const int sqrt_range = sqrt_rmax - sqrt_rmin;
  const int nRadii = getOptimalFFTSizeDown((int)sqrt_range);

  const float tscale = float(nAngles / CV_PI);
  const float rscale = float(nRadii - 1) / (sqrt_rmax - sqrt_rmin);
  const float rscale2 = rscale * std::sqrt(mscale);
  const float rmin_offset = sqrt_rmin * rscale;

  const cv::Size lpSize(nRadii, nAngles);

  c_acm2polar_reducer reducer(acm, lpSize, acmSize, cx, cy, rscale2, rmin_offset, tscale, nRadii, nAngles);

  // y range is [0..acmSize.height / 2] inclusive:
  parallel_reduce(0, acmSize.height / 2 + 1, reducer);
  divideImages(reducer.acmplr, reducer.cntr, acmplr);
}
#endif

} // namespace


static double estimateMedian(cv::InputArray image, cv::InputArray mask = cv::noArray())
{
  INSTRUMENT_REGION("");
  //  double mv = cv::mean(image, mask)[0];
  //  CF_DEBUG("median: %g", mv);

  const cv::Mat1f src = image.getMat();
  const cv::Mat1b msk = mask.getMat();

  const int stepX = std::max(1, src.cols / 64);
  const int stepY = std::max(1, src.rows / 64);

  std::vector<float> backgroundPixels;
  backgroundPixels.reserve(4096); // 64 * 64

  if ( msk.empty() ) {
    for( int y = 0; y < src.rows; y += stepY ) {
      const float * srcp = src[y];
      for( int x = 0; x < src.cols; x += stepX ) {
        backgroundPixels.push_back(srcp[x]);
      }
    }
  }
  else {
    for( int y = 0; y < src.rows; y += stepY ) {
      const float * srcp = src[y];
      const uint8_t * mskp = msk[y];
      for( int x = 0; x < src.cols; x += stepX ) {
        if ( mskp[x] ) {
          backgroundPixels.push_back(srcp[x]);
        }
      }
    }
  }

  if( backgroundPixels.empty() ) {
    return 0;
  }

  const size_t median_idx = backgroundPixels.size() / 2;
  std::nth_element(backgroundPixels.begin(),
      backgroundPixels.begin() + median_idx,
      backgroundPixels.end());

  const double mv = backgroundPixels[median_idx];
  // CF_DEBUG("median: %g", mv);

  return mv;
}

static bool computePackSizeForPhaseCorreation(const cv::Size & srcSize,
    const cv::Size & fftSize,
    cv::Rect & outputSrcROI,
    cv::Rect & outputDstROI)
{
  INSTRUMENT_REGION("");

  const int copyWidth = std::min(srcSize.width, fftSize.width);
  const int copyHeight = std::min(srcSize.height, fftSize.height);
  const int dstX = (fftSize.width - copyWidth + 1) / 2;
  const int dstY = (fftSize.height - copyHeight + 1) / 2;
  const int srcX = std::clamp((srcSize.width - copyWidth + 1) / 2, 0, srcSize.width - copyWidth);
  const int srcY = std::clamp((srcSize.height - copyHeight + 1) / 2, 0, srcSize.height - copyHeight);

  outputSrcROI = cv::Rect(srcX, srcY, copyWidth, copyHeight);
  outputDstROI = cv::Rect(dstX, dstY, copyWidth, copyHeight);

  return true;
}


cv::Size c_polar_phase_correlate::computeFFTPackSize(const cv::Size & expectedFrameSize,
    double downscaleFactor)
{
  // Warning: for correct cross-correltion directly in CCS packed format the spectrum size must be even
  // otherwise the bandpass filter become not symmetrical due to embedded sign alternating
  const int W = getOptimalFFTSizeDown(cvRound(expectedFrameSize.width / downscaleFactor));
  const int H = getOptimalFFTSizeDown(cvRound(expectedFrameSize.height / downscaleFactor));
  return cv::Size(std::max(4, W), std::max(4, H));

}

bool c_polar_phase_correlate::setup(const cv::Size & expectedFrameSize, c_polar_phase_correlate_options & opts)
{
  INSTRUMENT_REGION("");

  if( expectedFrameSize.empty() ) {
    CF_ERROR("c_polar_phase_correlate: BAD expectedFrameSize specified : %dx%d",
        expectedFrameSize.width, expectedFrameSize.height);
    return false;
  }

  if( (_downscale_factor = opts.downscale_factor) < 1 ) {
     CF_ERROR("c_polar_phase_correlate: BAD downscale_factor specified : %g. Must be >= 1",
         opts.downscale_factor);
     return false;
   }

  _expectedFrameSize = expectedFrameSize;
  _fftSize = computeFFTPackSize(expectedFrameSize, _downscale_factor);
  _maxPooling = opts.maxPooling;
  _whitenPolarSpecs = opts.whitenPolarSpecs;
  _whitenTransSpecs = opts.whitenTransSpecs;
  _estimateRotation = opts.estimateRotation;
  _estimateTranslation = opts.estimateTranslation;
  _drc = opts.drc;

  if ( opts.gsigma1 != _gsigma1 ) {
    _gsigma1 = opts.gsigma1;
    _bp1.release();
  }

  if ( opts.gsigma2 != _gsigma2 ) {
    _gsigma2 = opts.gsigma2;
    _bp2.release();
  }

  if ( opts.gsigma3 != _gsigma3 ) {
    _gsigma3 = opts.gsigma3;
    _bp3.release();
  }
  if ( _aalpha != opts.apodization || _apodizationWindow.empty() ) {
    _aalpha = opts.apodization;
    _apodizationWindow.release();
  }

  _initialized = true;
  return true;
}

void c_polar_phase_correlate::release()
{
  _fftSize = cv::Size(0, 0);
  _referenceFrame.image.release();
  _referenceFrame.mask.release();
  _referenceFrame.spec.release();
  _referenceFrame.autospec.release();
  _referenceFrame.acm.release();
  _referenceFrame.acmp.release();
  _referenceFrame.acmpm.release();
  _referenceFrame.polarSpec.release();

  _currentFrame.image.release();
  _currentFrame.mask.release();
  _currentFrame.spec.release();
  _currentFrame.autospec.release();
  _currentFrame.acm.release();
  _currentFrame.acmp.release();
  _currentFrame.acmpm.release();
  _currentFrame.polarSpec.release();

  _apodizationWindow.release();
  _vlap2.release();
  _bp1.release();
  _bp2.release();
  _bp3.release();
  _crossSpectrumPolar.release();
  _correlationMapPolar.release();
  _derotatedCurrentImage.release();
  _derotatedCurrentSpec.release();
  _crossSpectrum.release();
  _correlationMap.release();
  _initialized = false;
}

void c_polar_phase_correlate::generateBandpassFilter(cv::Mat1f & filter, const cv::Size & size,
    double sigma, bool squared) const
{
  INSTRUMENT_REGION("");

  // Warning: for correct cross-correltion directly in CCS packed format the spectrum size must be even
  // otherwise the bandpass filter become not symmetrical due to embedded sign alternating
  // ilambda = _gsigma * (2 * sqrt(pi))
  // rho2 = (u^2 + v^2) * ilambda^2;
  //  squared == false: F(u, v) = rho2 * exp (-0.5 * rho2 )
  //  squared == true : F(u, v) = rho2 ^ 2 * exp (-rho2 )
  // The alternating +1 and -1 is also embedded into filter to avoid later fftSwapQudrants()

  const int rows = size.height;
  const int cols = size.width;

  filter.create(size);

  const uint8_t * filter_base = filter.ptr();
  const size_t filter_stride = filter.step;

  if ( sigma <= 0) {
    parallel_for(0, rows, [=](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict fltp = (float *)(filter_base + y * filter_stride);
        const float start_sign = (y & 1) ? -1.0f : 1.0f;
        for (int x = 0; x < cols; ++x) {
          fltp[x] = (x & 1) ? -start_sign : start_sign;
        }
      }
    });
  }
  else {
    const double ilambda_x = (2.0 * CV_PI * sigma) / cols;
    const double ilambda_y = (2.0 * CV_PI * sigma) / rows;
    const float ilambda_x2 = float(ilambda_x * ilambda_x);
    const float ilambda_y2 = float(ilambda_y * ilambda_y);

    parallel_for(0, rows, [=](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict fltp = (float *)(filter_base + y * filter_stride);

        const int fy = (y > rows / 2) ? (rows - y) : y;
        const float v2 = float(fy * fy * ilambda_y2);
        const float start_sign = (y & 1) ? -1.0f : 1.0f;

        for (int x = 0; x < cols; ++x) {
          const int fx = (x > cols / 2) ? (cols - x) : x;
          const float u2 = float(fx * fx * ilambda_x2);

          const float rho2 = u2 + v2;
          const float sign = (x & 1) ? -start_sign : start_sign;
          if ( squared ) {
            fltp[x] = sign * rho2 * rho2 * std::exp(-rho2);
          }
          else {
            fltp[x] = sign * rho2 * std::exp(-0.5f * rho2);
          }
        }
      }
    });
  }

  cv::multiply(filter, 1. / cv::norm(filter, cv::NORM_L1), filter);
}

bool c_polar_phase_correlate::setupInputFrame(cv::InputArray srcImage, cv::InputArray srcMask, Frame * frame)
{
  INSTRUMENT_REGION("");

  if( _fftSize.empty() ) {
    CF_ERROR("fftSize is empty");
    return false;
  }

  if( srcImage.empty() ) {
    CF_ERROR("Input image is empty");
    return false;
  }

  if ( srcImage.type() != CV_32FC1 ) {
    CF_ERROR("Bad input image type: depth=%d channels=%d. Must be CV_32FC1",
        srcImage.depth(), srcImage.channels() );
    return false;
  }

  if ( !srcMask.empty() && srcMask.type() != CV_8UC1 ) {
    CF_ERROR("Bad input mask type: depth=%d channels=%d. Must be CV_8UC1",
        srcMask.depth(), srcMask.channels() );
    return false;
  }


  cv::Mat src, msk;

  const double scale = 0.5 / _downscale_factor;
  const cv::Mat1b & SE33 = morphse33();

  if( !_maxPooling ) {
    cv::resize(srcImage, src, cv::Size(0, 0), scale, scale, cv::INTER_AREA);
  }
  else {
    cv::dilate(srcImage, src, SE33);
    cv::resize(src, src, cv::Size(0, 0), scale, scale, cv::INTER_AREA);
  }

  if( !srcMask.empty() ) {
    cv::resize(srcMask, msk, src.size(), scale, scale, cv::INTER_NEAREST);
  }

  computePackSizeForPhaseCorreation(src.size(), _fftSize, frame->srcROI, frame->dstROI);
  frame->image.create(_fftSize);
  frame->image.setTo(0);
  if ( msk.empty() ) {

    INSTRUMENT_REGION("windowed_apodization");

    normalizeMeanStdev(src(frame->srcROI), frame->image(frame->dstROI), _drc);

    if ( _aalpha > 1 ) {
      if( _apodizationWindow.size() != _fftSize ) {
        _apodizationWindow.create(_fftSize);
        _apodizationWindow.setTo(0);

        const cv::Size apodizationSize(_fftSize.width/ 2, _fftSize.height / 2);
        const int startX = (_fftSize.width - apodizationSize.width) / 2;
        const int startY = (_fftSize.height - apodizationSize.height) / 2;
        const cv::Rect centerROI(startX, startY, apodizationSize.width, apodizationSize.height);
        fftCreateSuperEllipticalApodizationWindow(_apodizationWindow(centerROI), apodizationSize, _aalpha);
      }

      //  CF_DEBUG("dstROI: x=%d y=%d w=%d h=%d: _apodizationWindow: %dx%d _fftSize: %dx%d",
      //    frame->dstROI.x, frame->dstROI.y, frame->dstROI.width, frame->dstROI.height,
      //    _apodizationWindow.cols, _apodizationWindow.rows,
      //    _fftSize.width, _fftSize.height);

      cv::multiply(frame->image, _apodizationWindow, frame->image);
    }

  }
  else {
    INSTRUMENT_REGION("masked_apodization");

    normalizeMeanStdev(src(frame->srcROI), frame->image(frame->dstROI), _drc, msk(frame->srcROI));

    if ( _aalpha > 1 ) {
      //const double maskScale = std::max(1.0 / _aalpha, std::max(3.0 / msk.cols, 3.0 / msk.rows));
      const double maskScale = std::clamp(2.0 / _aalpha, std::max(3.0 / msk.cols, 3.0 / msk.rows), 1.0);

      cv::resize(msk, msk, cv::Size(), maskScale, maskScale, cv::INTER_NEAREST);
      cv::erode(msk, msk, SE33, cv::Point(-1,-1), 1, cv::BORDER_CONSTANT, cv::Scalar::all(0));
      cv::resize(msk, msk, src.size(), 0, 0, cv::INTER_LINEAR);

      const cv::Rect roi(frame->dstROI.x, frame->dstROI.y, src.cols, src.rows);
      multiplyImages(frame->image(roi), msk(frame->srcROI), frame->image(roi), CV_32F, 1. / 255);
    }
  }


  // CCS packed output
  if ( true ) {
    INSTRUMENT_REGION("dft");
    cv::dft(frame->image, frame->spec, cv::DFT_REAL_OUTPUT);
  }

  // Compute auto cross spectrum in CCS
  if (_estimateRotation ) {

    if ( _bp1.size() != _fftSize ) {
      generateBandpassFilter(_bp1, _fftSize, _gsigma1, true);
    }

    if ( fftAutoCrossSpectrumWeightedCCS(frame->spec, _bp1, frame->autospec) <= 0 ) {
      CF_ERROR("fftAutoCrossSpectrumWeightedCCS() fails");
      return false;
    }

    cv::idft(frame->autospec, frame->acm, cv::DFT_REAL_OUTPUT | cv::DFT_SCALE);

    acm2plr(frame->acm, frame->acmp, numAngles);
    //acm2lplr(frame->acm, frame->acmp, numAngles);

    const cv::Size polarSize = frame->acmp.size();
    if (_vlap2.size() != polarSize ) {
      fftGenerateDiscreteLaplacianFilter(_vlap2, polarSize, false);
    }

    if (!fftPPSDecompositionCCS(frame->acmp, _vlap2, frame->polarSpec, cv::noArray())) {
      CF_ERROR("fftPPSDecompositionCCS() failed for current polar frame");
      return false;
    }
  }

  return true;
}

bool c_polar_phase_correlate::setCurrentImage(cv::InputArray currentImage, cv::InputArray currentMask)
{
  return setupInputFrame(currentImage, currentMask, &_currentFrame);
}

bool c_polar_phase_correlate::setReferenceImage(cv::InputArray referenceImage, cv::InputArray referenceMask)
{
  return setupInputFrame(referenceImage, referenceMask, &_referenceFrame);
}

bool c_polar_phase_correlate::estimatePeakLocation(const cv::Mat1f & correlationMap,
    double crossEnergyScale, double threshold, double gsigma,
    cv::Point2f & outPeakPos,
    double & outPeakVal,
    const cv::Rect & searchROI /*= cv::Rect()*/) const
{
  INSTRUMENT_REGION("");

  static constexpr double safe_min = std::numeric_limits<double>::min();

  const int rows = correlationMap.rows;
  const int cols = correlationMap.cols;

  cv::Point maxPos;
  double measuredPeakValue = 0;
  if( searchROI.empty() ) {
    cv::minMaxLoc(correlationMap, nullptr, &measuredPeakValue, nullptr, &maxPos);
  }
  else {
    cv::minMaxLoc(correlationMap(searchROI), nullptr, &measuredPeakValue, nullptr, &maxPos);
    maxPos.x += searchROI.x;
    maxPos.y += searchROI.y;
  }

  const int x0 = maxPos.x, y0 = maxPos.y;

  const int R = (gsigma > 0) ? int(3 * gsigma) + 1 : 11;
  if( x0 < R || x0 >= cols - R || y0 < R || y0 >= rows - R ) {
    CF_DEBUG("Bad maxPos: x=%d y=%d (R=%d)", maxPos.x, maxPos.y, R);
    return false;
  }

  double sw = 0, sx = 0, sy = 0;

  const double RSCALE = -3. / ((double) R * R);

  const uint8_t * cmap_base = correlationMap.ptr(y0);
  const size_t cmap_stride = correlationMap.step;

  for( int dy = -R; dy <= R; ++dy ) {
    const float * __restrict srcp = (const float*) (cmap_base + dy * cmap_stride);
    for( int dx = -R; dx <= R; ++dx ) {
      const double intens = srcp[x0 + dx] * crossEnergyScale;
      if( intens > threshold ) {
        const double v = intens - threshold;
        const double dx2 = (double) dx * dx;
        const double dy2 = (double) dy * dy;
        const double w = v * std::exp((dx2 + dy2) * RSCALE);
        sw += w;
        sx += w * dx;
        sy += w * dy;
      }
    }
  }

  if( !(sw > safe_min) ) {
    CF_DEBUG("Bad sw = %g", sw);
    return false;
  }

  outPeakPos.x = maxPos.x + sx / sw;
  outPeakPos.y = maxPos.y + sy / sw;
  outPeakVal = measuredPeakValue;

  return true;
}

bool c_polar_phase_correlate::estimateRotationPeak(const cv::Mat1f & correlationMap,double crossEnergyScale,
    cv::Point2f & outPeakPos, double & outPeakVal) const
{
  INSTRUMENT_REGION("");

  const int cols = correlationMap.cols;
  const int rows = correlationMap.rows;
  const int R = (_gsigma2 > 0) ? int(3 * _gsigma2) + 1 : 5;
  const int roi_beg = std::max(0, cols / 2 - R);
  const int roi_end = std::min(cols, cols / 2 + R + 1);
  const int roi_w = roi_end - roi_beg;
  const cv::Rect searchROI(roi_beg, 0, roi_w, rows);
  const double threshold = std::sqrt(1.0 / correlationMap.total());
  return estimatePeakLocation(correlationMap, crossEnergyScale, threshold, _gsigma2,
      outPeakPos, outPeakVal, searchROI);
}

bool c_polar_phase_correlate::estimateTranslationPeak(const cv::Mat1f & correlationMap,double crossEnergyScale,
    cv::Point2f & outPeakPos, double & outPeakVal) const
{
  const double threshold = std::sqrt(1.0 / correlationMap.total());
  return estimatePeakLocation(correlationMap, crossEnergyScale, threshold, _gsigma3,
      outPeakPos, outPeakVal, cv::Rect());
}



bool c_polar_phase_correlate::computeRotation(double & outAngleRadian)
{
  INSTRUMENT_REGION("");

  if (_currentFrame.acmp.empty() || _referenceFrame.acmp.empty()) {
    CF_ERROR("c_polar_phase_correlate: Frames are not initialized. Call setReferenceImage() and setCurrentImage() first.");
    return false;
  }

  const cv::Size polarSize = _currentFrame.polarSpec.size();
  if( _bp2.size() != polarSize) {
    generateBandpassFilter(_bp2, polarSize, _gsigma2, true);
  }

  double crossEnergy = 1.0;

  if (_whitenPolarSpecs) {
    if (!fftPhaseCorrelateWeightedCCS(_currentFrame.polarSpec, _referenceFrame.polarSpec, _bp2, _crossSpectrumPolar)) {
      CF_ERROR("fftPhaseCorrelateWeightedCCS() failed in polar compute");
      return false;
    }
  }
  else {
    crossEnergy = fftCrossSpectrumWeightedCCS(_currentFrame.polarSpec, _referenceFrame.polarSpec, _bp2, _crossSpectrumPolar);
    if (crossEnergy <= 0) {
      CF_ERROR("fftCrossSpectrumWeightedCCS() failed in polar compute: crossEnergy=%g", crossEnergy);
      return false;
    }
  }

  cv::idft(_crossSpectrumPolar, _correlationMapPolar, cv::DFT_REAL_OUTPUT);

  cv::Point2f peakPos;
  double peakVal = 0;

  const double crossEnergyScale = 1 / std::sqrt(crossEnergy);
  if (!estimateRotationPeak(_correlationMapPolar, crossEnergyScale, peakPos, peakVal)) {
    CF_ERROR("estimatePolarPeakY() failed to localize valid correlation spot");
    return false;
  }

  const double shift_x = std::abs(peakPos.x - _fftSize.width / 2);
  const double shift_y = std::abs(peakPos.y - _fftSize.height / 2);
  const double score_correction = _fftSize.area() / ((_fftSize.width - shift_x) * (_fftSize.height - shift_y));
  if (_whitenPolarSpecs) {
    _rotationScore = peakVal * score_correction;
  }
  else {
    _rotationScore = peakVal * score_correction / std::sqrt(crossEnergy);
  }

  const double deltaPixels = peakPos.y - _currentFrame.acmp.rows / 2;
  const double tscale = CV_PI / numAngles;
  outAngleRadian = deltaPixels * tscale;

  CF_DEBUG("Rotation: X=%g Y=%g Score=%g delta: %g deg (%g px)", peakPos.x, peakPos.y, _rotationScore,
      outAngleRadian * 180.0 / CV_PI, deltaPixels);

  return true;
}

bool c_polar_phase_correlate::computeTranslation(double orientationAngleRadian, cv::Vec2f & outTranslation)
{
  INSTRUMENT_REGION("");

  if( _currentFrame.image.empty() || _referenceFrame.image.empty() ) {
    CF_ERROR("c_polar_phase_correlate: Frames are not initialized.");
    return false;
  }

  const int cols = _referenceFrame.image.cols;
  const int rows = _referenceFrame.image.rows;

  static constexpr double max_pixel_shift_threshold = 1.0;
  const double half_w = cols / 2.0;
  const double half_h = rows / 2.0;
  const double max_radius = std::sqrt(half_w * half_w + half_h * half_h);
  const double max_shift_px = max_radius * std::abs(orientationAngleRadian);
  const bool need_warp = max_shift_px >= max_pixel_shift_threshold;

  if( !need_warp ) {
    _currentFrame.image.copyTo(_derotatedCurrentImage);
  }
  else {
    INSTRUMENT_REGION("warpAffine");

    const cv::Mat M =
        cv::getRotationMatrix2D(cv::Point2f(cols / 2.f, rows / 2.f),
            orientationAngleRadian * 180 / CV_PI, 1.0);

    cv::warpAffine(_currentFrame.image, _derotatedCurrentImage, M, _referenceFrame.image.size(),
        cv::INTER_CUBIC | cv::WARP_INVERSE_MAP, cv::BORDER_CONSTANT, cv::Scalar::all(0));
  }

  if ( true ) {
    INSTRUMENT_REGION("dft");
    cv::dft(_derotatedCurrentImage, _derotatedCurrentSpec, cv::DFT_REAL_OUTPUT);
  }

  if ( _bp3.size() != _fftSize ) {
    generateBandpassFilter(_bp3, _fftSize, _gsigma3, true);
  }

  double crossEnergyScale = 1;

  if( _whitenTransSpecs ) {
    if( !fftPhaseCorrelateWeightedCCS(_derotatedCurrentSpec, _referenceFrame.spec, _bp3, _crossSpectrum) ) {
      CF_ERROR("fftPhaseCorrelateWeightedCCS() failed in computeTranslation");
      return false;
    }
  }
  else {
    double crossEnergy = fftCrossSpectrumWeightedCCS(_derotatedCurrentSpec, _referenceFrame.spec, _bp3, _crossSpectrum);
    if( crossEnergy <= 0 ) {
      CF_ERROR("fftCrossSpectrumWeightedCCS() failed in computeTranslation");
      return false;
    }
    crossEnergyScale = 1 / std::sqrt(crossEnergy);
  }

  if ( true ) {
    INSTRUMENT_REGION("idft");
    cv::idft(_crossSpectrum, _correlationMap, cv::DFT_REAL_OUTPUT);
  }

  cv::Point2f peakPos;
  double peakVal = 0;

  estimateTranslationPeak(_correlationMap, crossEnergyScale, peakPos, peakVal);

  const double shift_x = std::abs(peakPos.x - _fftSize.width / 2);
  const double shift_y = std::abs(peakPos.y - _fftSize.height / 2);
  const double score_correction = _fftSize.area() / ((_fftSize.width - shift_x) * (_fftSize.height - shift_y));
  if (_whitenTransSpecs) {
    _translationScore = peakVal * score_correction;
  }
  else {
    _translationScore = peakVal * score_correction * crossEnergyScale ;
  }


  const float delta_x = peakPos.x - cols / 2;
  const float delta_y = peakPos.y - rows / 2;

  const float tx_ref = 2 * _downscale_factor * (delta_x +
      (_currentFrame.srcROI.x - _currentFrame.dstROI.x) -
      (_referenceFrame.srcROI.x - _referenceFrame.dstROI.x));

  const float ty_ref = 2 * _downscale_factor * (delta_y +
      (_currentFrame.srcROI.y - _currentFrame.dstROI.y) -
      (_referenceFrame.srcROI.y - _referenceFrame.dstROI.y));

   if ( !need_warp ) {
     outTranslation[0] = -tx_ref;
     outTranslation[1] = -ty_ref;
   }
   else {
     // Rotate final translation vector into the coordinate system of the CURRENT frame
     // to simplify callers remap() step
     const double ca = std::cos(-orientationAngleRadian);
     const double sa = std::sin(-orientationAngleRadian);
     outTranslation[0] = -float(tx_ref * ca - ty_ref * sa);
     outTranslation[1] = -float(tx_ref * sa + ty_ref * ca);
   }

   CF_DEBUG("Translation: Score=%g CUR: dX=%g dY=%g REF: dX=%g dY=%g",
       _translationScore, outTranslation[0], outTranslation[1], tx_ref, ty_ref);

  return true;
}

bool c_polar_phase_correlate::compute(double & outputEstimatedRotation, cv::Vec2f & outputEstimatedTranslation)
{
  INSTRUMENT_REGION("");

  outputEstimatedRotation = 0.0;
  outputEstimatedTranslation = cv::Vec2f(0.f, 0.f);

  if (_estimateRotation && !computeRotation(outputEstimatedRotation) ) {
    CF_ERROR("computeOrientation() failed");
    return false;
  }

  if ( _estimateTranslation && !computeTranslation(outputEstimatedRotation, outputEstimatedTranslation)) {
    CF_ERROR("computeTranslation() failed");
    return false;
  }

  return true;
}


bool serialize_polar_phase_correlate_options(c_config_setting section, bool save,
    c_polar_phase_correlate_options & opts)
{
  SERIALIZE_OPTION(section, save, opts, downscale_factor);
  SERIALIZE_OPTION(section, save, opts, drc);
  SERIALIZE_OPTION(section, save, opts, gsigma1);
  SERIALIZE_OPTION(section, save, opts, gsigma2);
  SERIALIZE_OPTION(section, save, opts, gsigma3);
  SERIALIZE_OPTION(section, save, opts, apodization);
  SERIALIZE_OPTION(section, save, opts, maxPooling);
  SERIALIZE_OPTION(section, save, opts, whitenPolarSpecs);
  SERIALIZE_OPTION(section, save, opts, whitenTransSpecs);
  SERIALIZE_OPTION(section, save, opts, estimateRotation);
  SERIALIZE_OPTION(section, save, opts, estimateTranslation);
  return true;
}
