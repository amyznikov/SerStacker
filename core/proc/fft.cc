/*
 * fft.cc
 *
 *  Created on: Oct 21, 2020
 *      Author: amyznikov
 */

#include "fft.h"
#include <core/proc/run-loop.h>
#include <core/proc/pixtype.h>
#include <core/debug.h>

static int fftFindOptimalSize(int srcSize, int psfRadius, bool forceEvenSize)
{
  const int mininalSize = srcSize + 2 * psfRadius;
  int w = cv::getOptimalDFTSize(srcSize);

  if ( !forceEvenSize ) {
    while( w < mininalSize ) {
      w = cv::getOptimalDFTSize(w + 1);
    }
  }
  else {
    while ((w < mininalSize) || (w & 0x1)) {
      w = cv::getOptimalDFTSize(w + 1);
    }
  }

  return w;
}

cv::Size fftGetOptimalSize(const cv::Size & srcSize, cv::Size psfRadius, cv::Rect * roirc, bool forceEvenSize)
{
  const cv::Size fftSize(fftFindOptimalSize(srcSize.width, psfRadius.width, forceEvenSize),
      fftFindOptimalSize(srcSize.height, psfRadius.height, forceEvenSize));

  if( roirc ) {
    const int border_top = (fftSize.height - srcSize.height) / 2;
    const int border_left = (fftSize.width - srcSize.width) / 2;
    *roirc = cv::Rect(border_left, border_top, srcSize.width, srcSize.height);
  }

  return fftSize;
}

// Adjust rectangular ROI of the planet to an optimal square shape for FFT
cv::Rect fftGetOptimalSquaredROI(const cv::Size & imageSize, const cv::Rect & rawROI)
{
  const int centerX = rawROI.x + rawROI.width / 2;
  const int centerY = rawROI.y + rawROI.height / 2;
  const int maxSide = std::max(rawROI.width, rawROI.height);

  // Search for the optimal size strictly a multiple of 2
  int optimalSide = cv::getOptimalDFTSize(maxSide);
  while (optimalSide % 2 != 0) {
    optimalSide = cv::getOptimalDFTSize(optimalSide + 1);
  }

  // Protect against exceeding the physical frame dimensions
  if( optimalSide > imageSize.width || optimalSide > imageSize.height ) {
    const int absoluteMaxSide = std::min(imageSize.width, imageSize.height);
    int safeSide = absoluteMaxSide;
    while (safeSide > 0) {
      // Find an even size that is optimal for DFT
      if( safeSide % 2 == 0 && cv::getOptimalDFTSize(safeSide) == safeSide ) {
        break;
      }
      --safeSide;
    }
    optimalSide = safeSide;
  }

  // Safe position of a square with an even size
  int newX = centerX - optimalSide / 2;
  if (newX + optimalSide > imageSize.width) {
    newX = imageSize.width - optimalSide;
  }
  if (newX < 0) {
    newX = 0;
  }

  int newY = centerY - optimalSide / 2;
  if (newY + optimalSide > imageSize.height) {
    newY = imageSize.height - optimalSide;
  }
  if (newY < 0) {
    newY = 0;
  }

  return cv::Rect(newX, newY, optimalSide, optimalSide);
}

bool fftCopyMakeBorder(cv::InputArray src, cv::OutputArray dst, const cv::Size & fftSize,
    cv::Rect * outrc, cv::BorderTypes borderType)
{
  INSTRUMENT_REGION("");
  const cv::Size src_size = src.size();

  if ( fftSize.width < src_size.width || fftSize.height < src_size.height ) {
    CF_ERROR("Invalid argument: fftSize (%dx%d) must be >= src.size() (%dx%d)",
        fftSize.width, fftSize.height, src_size.width, src_size.height );
    return false;
  }

  if ( src_size.width == fftSize.width && src_size.height == fftSize.height ) {
    const cv::Mat srcm = src.getMat();
    const cv::Mat dstm = dst.getMat();
    if ( srcm.data != dstm.data || srcm.step != dstm.step ) {
      src.copyTo(dst);
    }
    if ( outrc ) {
      *outrc = cv::Rect(0, 0, src_size.width, src_size.height);
    }
  }
  else {
    const int border_top = (fftSize.height - src_size.height) / 2;
    const int border_bottom = (fftSize.height - src_size.height - border_top);
    const int border_left = (fftSize.width - src_size.width ) / 2;
    const int border_right = (fftSize.width - src_size.width - border_left);
    cv::copyMakeBorder(src, dst, border_top, border_bottom, border_left, border_right, borderType);
    if ( outrc ) {
      * outrc = cv::Rect(border_left, border_top, src_size.width, src_size.height);
    }
  }

  return true;
}

bool fftImageToSpectrum(cv::InputArray _src, cv::OutputArray _dst, const cv::Size & fftSize, bool centerDC)
{
  if( _src.type() != CV_32FC1 && _src.type() != CV_32FC2  ) {
    CF_ERROR("Invalid argument: CV_32FC1 or CV_32FC2 input image expected");
    return false;
  }

  cv::Mat src_padded;
  if( fftSize.empty() || _src.size() == fftSize ) {
    src_padded = _src.getMat();
  }
  else {
    fftCopyMakeBorder(_src, src_padded, fftSize);
  }

  cv::dft(src_padded, _dst, cv::DFT_COMPLEX_OUTPUT);
  if( centerDC ) {
    fftSwapQuadrants(_dst.getMatRef());
  }

  return true;
}

void fftSwapQuadrants(cv::InputArray _src, cv::OutputArray _dst)
{
  const cv::Mat src = _src.getMat();
  if (src.empty()) {
    _dst.release();
    return;
  }

  cv::Mat dst = createOutOfPlaceSameSize(src, _dst, src.type());

  const int cx = (src.cols + 1) >> 1;
  const int cy = (src.rows + 1) >> 1;
  const int inv_cx = src.cols - cx;
  const int inv_cy = src.rows - cy;

  cv::Mat src_q0(src, cv::Rect(0, 0, cx, cy));
  cv::Mat src_q1(src, cv::Rect(cx, 0, inv_cx, cy));
  cv::Mat src_q2(src, cv::Rect(0, cy, cx, inv_cy));
  cv::Mat src_q3(src, cv::Rect(cx, cy, inv_cx, inv_cy));

  cv::Mat dst_q0(dst, cv::Rect(inv_cx, inv_cy, cx, cy));  // q0 -> q3
  cv::Mat dst_q1(dst, cv::Rect(0, inv_cy, inv_cx, cy));   // q1 -> q2
  cv::Mat dst_q2(dst, cv::Rect(inv_cx, 0, cx, inv_cy)); // q2 -> q1
  cv::Mat dst_q3(dst, cv::Rect(0, 0, inv_cx, inv_cy));  // q3 -> q0

  src_q0.copyTo(dst_q0);
  src_q1.copyTo(dst_q1);
  src_q2.copyTo(dst_q2);
  src_q3.copyTo(dst_q3);

  assignOutOfPlace(_dst, dst);
}


void fftSwapQuadrants(cv::InputOutputArray _spec)
{
  const cv::Mat src = _spec.getMat();
  if (src.empty()) {
    return;
  }

  cv::Mat dst(src.size(), src.type());

  const int cx = (src.cols + 1) >> 1;
  const int cy = (src.rows + 1) >> 1;
  const int inv_cx = src.cols - cx;
  const int inv_cy = src.rows - cy;

  cv::Mat src_q0(src, cv::Rect(0, 0, cx, cy));
  cv::Mat src_q1(src, cv::Rect(cx, 0, inv_cx, cy));
  cv::Mat src_q2(src, cv::Rect(0, cy, cx, inv_cy));
  cv::Mat src_q3(src, cv::Rect(cx, cy, inv_cx, inv_cy));

  cv::Mat dst_q0(dst, cv::Rect(inv_cx, inv_cy, cx, cy));  // q0 -> q3
  cv::Mat dst_q1(dst, cv::Rect(0, inv_cy, inv_cx, cy));   // q1 -> q2
  cv::Mat dst_q2(dst, cv::Rect(inv_cx, 0, cx, inv_cy)); // q2 -> q1
  cv::Mat dst_q3(dst, cv::Rect(0, 0, inv_cx, inv_cy));  // q3 -> q0

  src_q0.copyTo(dst_q0);
  src_q1.copyTo(dst_q1);
  src_q2.copyTo(dst_q2);
  src_q3.copyTo(dst_q3);

  _spec.move(dst);
}

/* Module = sqrt(Re^2 + Im^2) */
bool fftSpectrumMagnitude(cv::InputArray _cart, cv::OutputArray _dst, bool swapQuadrants)
{
  if( _cart.empty() || _cart.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 complex spectrum is expected on input");
    return false;
  }

  if ( _dst.fixedType() && _dst.type() != CV_32FC1 ) {
    CF_ERROR("Invalid argument: CV_32FC1 spectrum magnitude is expected on output");
    return false;
  }

  if( _dst.fixedSize() && _dst.size() != _cart.size() ) {
    CF_ERROR("Invalid argument: output spectrum fixed size %dx%d does not match input size %dx%d",
        _dst.cols(), _dst.rows(), _cart.cols(), _cart.rows());
    return false;
  }

  static const float safe_min = std::sqrt(std::numeric_limits<float>::min()); // ~1.08e-19f
  static const float safe_max = std::sqrt(std::numeric_limits<float>::max()); // ~1.84e19f;

  const cv::Size size = _cart.size();
  const cv::Mat2f cart = _cart.getMat();
  const uint8_t * cart_base = cart.ptr();
  const size_t cart_stride = cart.step;

  cv::Mat1f polar = createOutOfPlace(_cart, _dst, size, CV_32FC1);
  uint8_t * polar_base = polar.ptr();
  const size_t polar_stride = polar.step;

  if (!swapQuadrants) {
    parallel_for(0, size.height, [=](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        const float * cartp = (const float * )(cart_base + y * cart_stride);
        float * __restrict polarp = (float * )(polar_base + y * polar_stride);

        for ( int x = 0; x < size.width; ++x, cartp += 2, polarp += 1 ) {
          const float re = cartp[0];
          const float im = cartp[1];
          const float max_val = std::fmax(std::abs(re), std::abs(im));
          polarp[0] = (max_val >= safe_max) ? std::numeric_limits<float>::max() :
              (max_val > safe_min ? std::sqrt(re * re + im * im) : 0);
        }
      }
    });
  }
  else {
    // Centers for shifts
    const int cx = size.width / 2;
    const int cy = size.height / 2;

    parallel_for(0, size.height, [=](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        // target row dst_y accounting for the offset
        const int dst_y = (y < cy) ? (y + size.height - cy) : (y - cy);

        const float * cartp = (const float * )(cart_base + y * cart_stride);
        float * __restrict polarp = (float * )(polar_base + dst_y * polar_stride);

        for ( int x = 0; x < size.width; ++x, cartp += 2 ) {
          // target column dst_x accounting for the shift
          const int dst_x = (x < cx) ? (x + size.width - cx) : (x - cx);

          const float re = cartp[0];
          const float im = cartp[1];
          const float max_val = std::fmax(std::abs(re), std::abs(im));
          polarp[dst_x] = (max_val >= safe_max) ? std::numeric_limits<float>::max() :
              (max_val > safe_min ? std::sqrt(re * re + im * im) : 0);
        }
      }
    });
  }

  assignOutOfPlace(_dst, polar);
  return true;
}

/* Power = Re^2 + Im^2 */
bool fftSpectrumPower(cv::InputArray _cart, cv::OutputArray _dst, bool swapQuadrants)
{
  if( _cart.empty() || _cart.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 complex spectrum is expected on input");
    return false;
  }

  if ( _dst.fixedType() && _dst.type() != CV_32FC1 ) {
    CF_ERROR("Invalid argument: CV_32FC1 spectrum power is expected on output");
    return false;
  }

  if( _dst.fixedSize() && _dst.size() != _cart.size() ) {
    CF_ERROR("Invalid argument: output spectrum fixed size %dx%d does not match input size %dx%d",
        _dst.cols(), _dst.rows(), _cart.cols(), _cart.rows());
    return false;
  }

  static const float safe_min = std::sqrt(std::numeric_limits<float>::min()); // ~1.08e-19f
  static const float safe_max = std::sqrt(std::numeric_limits<float>::max()); // ~1.84e19f;

  const cv::Size size = _cart.size();

  const cv::Mat2f cart = _cart.getMat();
  const uint8_t * cart_base = cart.ptr();
  const size_t cart_stride = cart.step;

  cv::Mat1f polar = createOutOfPlace(_cart, _dst, size, CV_32FC1);
  uint8_t * polar_base = polar.ptr();
  const size_t polar_stride = polar.step;

  if ( !swapQuadrants ) {

    parallel_for(0, size.height, [=](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        const float * cartp = (const float * )(cart_base + y * cart_stride);
        float * __restrict polarp = (float * )(polar_base + y * polar_stride);

        for ( int x = 0; x < size.width; ++x, cartp += 2, polarp += 1 ) {
          const float re = cartp[0];
          const float im = cartp[1];
          const float max_val = std::fmax(std::abs(re), std::abs(im));
          polarp[0] = (max_val >= safe_max) ? std::numeric_limits<float>::max() :
              (max_val > safe_min ? (re * re + im * im) : 0);
        }
      }
    });
  }
  else {
    // Centers for shifts
    const int cx = size.width / 2;
    const int cy = size.height / 2;

    parallel_for(0, size.height, [=](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        // target row dst_y accounting for the offset
        const int dst_y = (y < cy) ? (y + size.height - cy) : (y - cy);

        const float * cartp = (const float * )(cart_base + y * cart_stride);
        float * __restrict polarp = (float * )(polar_base + dst_y * polar_stride);

        for ( int x = 0; x < size.width; ++x, cartp += 2 ) {
          // target column dst_x accounting for the shift
          const int dst_x = (x < cx) ? (x + size.width - cx) : (x - cx);

          const float re = cartp[0];
          const float im = cartp[1];
          const float max_val = std::fmax(std::abs(re), std::abs(im));
          polarp[dst_x] = (max_val >= safe_max) ? std::numeric_limits<float>::max() :
              (max_val > safe_min ? (re * re + im * im) : 0);
        }
      }
    });
  }

  assignOutOfPlace(_dst, polar);

  return true;
}

bool fftSpectrumPhase(cv::InputArray _src, cv::OutputArray _dst )
{
  if ( _src.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 input image expected ");
    return false;
  }

  if ( _dst.fixedType() && _dst.type() != CV_32FC1 ) {
    CF_ERROR("Invalid output argument: CV_32FC1 output image expected ");
    return false;
  }

  const cv::Mat2f src = _src.getMat();

  cv::Mat1f tmp;
  cv::Mat1f dst;
  if ( src.data != _dst.getMatRef().data ) {
    _dst.create(src.size(), CV_32F);
    dst = _dst.getMatRef();
  }
  else {
    tmp.create(src.size());
    dst = tmp;
  }

  parallel_loop(0, src.rows, [&src, &dst](int y) {
    for ( int x = 0; x < src.cols; ++x ) {
      dst[y][x] = std::atan2(src[y][x][1], src[y][x][0]);
    }
  });

  if ( !tmp.empty() ) {
    _dst.move(tmp);
  }

  return true;
}

/**
 * CV_32FC1 CCS input -> CV_32FC1 Polar Magnitude output
 * Single-Pass CCS Unpack + Polar Magnitude Conversion
 * Input:  CV_32FC1 CCS Packed Spectrum
 * Output: CV_32FC1 Polar Spectrum Magnitude
 * */
bool fftSpectrumMagnitudeCCS(cv::InputArray _ccsSpectrum, cv::OutputArray _outputMagnitude, bool centerDC)
{
  if ( _ccsSpectrum.empty() || _ccsSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 CCS packed input spectrum expected");
    return false;
  }
  if ( _outputMagnitude.fixedType() && _outputMagnitude.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 output spectrum Magnitude destination expected");
    return false;
  }

  const int rows = _ccsSpectrum.rows(); // M
  const int cols = _ccsSpectrum.cols(); // N
  const int half_rows = (rows + 1) / 2;
  const int half_cols = (cols + 1) / 2;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  static const float safe_min = std::sqrt(std::numeric_limits<float>::min()); // ~1.08e-19f
  static const float safe_max = std::sqrt(std::numeric_limits<float>::max()); // ~1.84e19f;

  const int shift_y = centerDC ? (rows / 2) : 0;
  const int shift_x = centerDC ? (cols / 2) : 0;

  const cv::Mat1f ccsSpectrum = _ccsSpectrum.getMat();
  const uint8_t * ccs_base = ccsSpectrum.ptr();
  const size_t ccs_stride = ccsSpectrum.step;

  cv::Mat1f outputMagnitude = createOutOfPlaceSameSize(_ccsSpectrum, _outputMagnitude, CV_32FC1);
  uint8_t * polar_base = outputMagnitude.ptr();
  const size_t polar_stride = outputMagnitude.step;

  parallel_for(0, rows, [=](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {

      const int dst_y = ((y + shift_y) < rows) ? y + shift_y : y + shift_y - rows;
      float * __restrict polarp = (float*)(polar_base + dst_y * polar_stride);

      // 1. DC (X = 0)
      if ( true ) {
        const int dst_x = shift_x;
        float re = 0, im = 0;
        if (y == 0) {
          re = *((const float *)(ccs_base + 0 * ccs_stride));
        }
        else if (has_even_rows && y == rows / 2) {
          re = *((const float *)(ccs_base + (rows - 1) * ccs_stride));
        }
        else if (y < half_rows) {
          re = *((const float *)(ccs_base + (2 * y - 1) * ccs_stride));
          im = *((const float *)(ccs_base + (2 * y) * ccs_stride));
        }
        else {
          const int sym_y = rows - y;
          re = *((const float *)(ccs_base + (2 * sym_y - 1) * ccs_stride));
          im = -*((const float *)(ccs_base + (2 * sym_y) * ccs_stride));
        }

        const float max_val = std::fmax(std::abs(re), std::abs(im));
        if (max_val >= safe_max) {
          polarp[dst_x] = std::numeric_limits<float>::max(); // mag
        }
        else if (max_val > safe_min ) {
          polarp[dst_x] = std::sqrt(re * re + im * im);
        }
        else {
          polarp[dst_x] = 0;
        }
      }

      // 2. Inner columns (0 < X < N/2)
      const float * ccsp = (const float * )(ccs_base + y * ccs_stride);
      const float * ccsp_sym = (const float *)(ccs_base + (y ? (rows - y) : 0 ) * ccs_stride);

      for (int x = 1; x < half_cols; ++x) {
        // Current element (x)
        if ( true ) {
          const int dst_x = ((x + shift_x) < cols) ? x + shift_x : x + shift_x - cols;
          const float re = ccsp[2 * x - 1];
          const float im = ccsp[2 * x];

          const float max_val = std::fmax(std::abs(re), std::abs(im));
          if (max_val >= safe_max) {
            polarp[dst_x] = std::numeric_limits<float>::max(); // mag
          }
          else if (max_val > safe_min ) {
            polarp[dst_x] = std::sqrt(re * re + im * im);
          }
          else {
            polarp[dst_x] = 0;
          }
        }

        // Symmetrical element (sym_x), conjugation
        if ( true ) {
          const int sym_x = cols - x;
          const int dst_sym_x = ((sym_x + shift_x) < cols) ? sym_x + shift_x : sym_x + shift_x - cols;
          const float re = ccsp_sym[2 * x - 1];
          const float im = -ccsp_sym[2 * x];

          const float max_val = std::fmax(std::abs(re), std::abs(im));
          if (max_val >= safe_max) {
            polarp[dst_sym_x] = std::numeric_limits<float>::max(); // mag
          }
          else if (max_val > safe_min ) {
            polarp[dst_sym_x] = std::sqrt(re * re + im * im);
          }
          else {
            polarp[dst_sym_x] = 0;
          }
        }
      }

      // 3. Nyquist column X = N/2
      if (has_even_cols) {
        const int last_ccs_col = cols - 1;
        const int x = cols / 2;
        const int dst_x = ((x + shift_x) < cols) ? x + shift_x : x + shift_x - cols;
        float re = 0.0f;
        float im = 0.0f;

        if (y == 0) {
          re = ((const float *)(ccs_base + 0 * ccs_stride))[last_ccs_col];
        }
        else if (has_even_rows && y == rows / 2) {
          re = ((const float *)(ccs_base + (rows - 1) * ccs_stride))[last_ccs_col];
        }
        else if (y < half_rows) {
          re = ((const float *)(ccs_base + (2 * y - 1) * ccs_stride))[last_ccs_col];
          im = ((const float *)(ccs_base + (2 * y) * ccs_stride))[last_ccs_col];
        }
        else {
          const int sym_y = rows - y;
          re = ((const float *)(ccs_base + (2 * sym_y - 1) * ccs_stride))[last_ccs_col];
          im = -((const float *)(ccs_base + (2 * sym_y) * ccs_stride))[last_ccs_col];
        }
        const float max_val = std::fmax(std::abs(re), std::abs(im));
        if (max_val >= safe_max) {
          polarp[dst_x] = std::numeric_limits<float>::max(); // mag
        }
        else if (max_val > safe_min ) {
          polarp[dst_x] = std::sqrt(re * re + im * im);
        }
        else {
          polarp[dst_x] = 0;
        }
      }
    }
  });

  assignOutOfPlace(_outputMagnitude, outputMagnitude);

  return true;
}

/**
 * CV_32FC1 CCS input -> CV_32FC1 Power output
 * Single-Pass CCS Unpack + Power Computation
 * Input:  CV_32FC1 CCS Packed Spectrum
 * Output: CV_32FC1 Spectrum Power
 * */
bool fftSpectrumPowerCCS(cv::InputArray _ccsSpectrum, cv::OutputArray _outputPower, bool centerDC)
{
  if( _ccsSpectrum.empty() || _ccsSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 CCS packed input spectrum expected");
    return false;
  }

  if( _outputPower.fixedType() && _outputPower.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 spectrum power output destination expected");
    return false;
  }

  const int rows = _ccsSpectrum.rows(); // M
  const int cols = _ccsSpectrum.cols(); // N
  const int half_rows = (rows + 1) / 2;
  const int half_cols = (cols + 1) / 2;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  static const float safe_min = std::sqrt(std::numeric_limits<float>::min()); // ~1.08e-19f
  static const float safe_max = std::sqrt(std::numeric_limits<float>::max()); // ~1.84e19f;

  const int shift_y = centerDC ? (rows / 2) : 0;
  const int shift_x = centerDC ? (cols / 2) : 0;

  const cv::Mat1f ccsSpectrum = _ccsSpectrum.getMat();
  const uint8_t * ccs_base = ccsSpectrum.ptr();
  const size_t ccs_stride = ccsSpectrum.step;

  cv::Mat1f outputPower = createOutOfPlaceSameSize(_ccsSpectrum, _outputPower, CV_32FC1);
  uint8_t * polar_base = outputPower.ptr();
  const size_t polar_stride = outputPower.step;

  parallel_for(0, rows, [=](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {

      const int dst_y = ((y + shift_y) < rows) ? y + shift_y : y + shift_y - rows;
      float * __restrict polarp = (float*)(polar_base + dst_y * polar_stride);

      // 1. DC (X = 0)
      if ( true ) {
        const int dst_x = shift_x;
        float re = 0, im = 0;
        if (y == 0) {
          re = *((const float *)(ccs_base + 0 * ccs_stride));
        }
        else if (has_even_rows && y == rows / 2) {
          re = *((const float *)(ccs_base + (rows - 1) * ccs_stride));
        }
        else if (y < half_rows) {
          re = *((const float *)(ccs_base + (2 * y - 1) * ccs_stride));
          im = *((const float *)(ccs_base + (2 * y) * ccs_stride));
        }
        else {
          const int sym_y = rows - y;
          re = *((const float *)(ccs_base + (2 * sym_y - 1) * ccs_stride));
          im = -*((const float *)(ccs_base + (2 * sym_y) * ccs_stride));
        }

        const float max_val = std::fmax(std::abs(re), std::abs(im));
        if (max_val >= safe_max) {
          polarp[dst_x] = std::numeric_limits<float>::max(); // mag
        }
        else if (max_val > safe_min ) {
          polarp[dst_x] = (re * re + im * im);
        }
        else {
          polarp[dst_x] = 0;
        }
      }

      // 2. Inner columns (0 < X < N/2)
      const float * ccsp = (const float * )(ccs_base + y * ccs_stride);
      const float * ccsp_sym = (const float *)(ccs_base + (y ? (rows - y) : 0 ) * ccs_stride);

      for (int x = 1; x < half_cols; ++x) {
        // Current element (x)
        if ( true ) {
          const int dst_x = ((x + shift_x) < cols) ? x + shift_x : x + shift_x - cols;
          const float re = ccsp[2 * x - 1];
          const float im = ccsp[2 * x];

          const float max_val = std::fmax(std::abs(re), std::abs(im));
          if (max_val >= safe_max) {
            polarp[dst_x] = std::numeric_limits<float>::max(); // mag
          }
          else if (max_val > safe_min ) {
            polarp[dst_x] = (re * re + im * im);
          }
          else {
            polarp[dst_x] = 0;
          }
        }

        // Symmetrical element (sym_x), conjugation
        if ( true ) {
          const int sym_x = cols - x;
          const int dst_sym_x = ((sym_x + shift_x) < cols) ? sym_x + shift_x : sym_x + shift_x - cols;
          const float re = ccsp_sym[2 * x - 1];
          const float im = -ccsp_sym[2 * x];

          const float max_val = std::fmax(std::abs(re), std::abs(im));
          if (max_val >= safe_max) {
            polarp[dst_sym_x] = std::numeric_limits<float>::max(); // mag
          }
          else if (max_val > safe_min ) {
            polarp[dst_sym_x] = (re * re + im * im);
          }
          else {
            polarp[dst_sym_x] = 0;
          }
        }
      }

      // 3. Nyquist column X = N/2
      if (has_even_cols) {
        const int last_ccs_col = cols - 1;
        const int x = cols / 2;
        const int dst_x = ((x + shift_x) < cols) ? x + shift_x : x + shift_x - cols;
        float re = 0.0f;
        float im = 0.0f;

        if (y == 0) {
          re = ((const float *)(ccs_base + 0 * ccs_stride))[last_ccs_col];
        }
        else if (has_even_rows && y == rows / 2) {
          re = ((const float *)(ccs_base + (rows - 1) * ccs_stride))[last_ccs_col];
        }
        else if (y < half_rows) {
          re = ((const float *)(ccs_base + (2 * y - 1) * ccs_stride))[last_ccs_col];
          im = ((const float *)(ccs_base + (2 * y) * ccs_stride))[last_ccs_col];
        }
        else {
          const int sym_y = rows - y;
          re = ((const float *)(ccs_base + (2 * sym_y - 1) * ccs_stride))[last_ccs_col];
          im = -((const float *)(ccs_base + (2 * sym_y) * ccs_stride))[last_ccs_col];
        }
        const float max_val = std::fmax(std::abs(re), std::abs(im));
        if (max_val >= safe_max) {
          polarp[dst_x] = std::numeric_limits<float>::max(); // mag
        }
        else if (max_val > safe_min ) {
          polarp[dst_x] = (re * re + im * im);
        }
        else {
          polarp[dst_x] = 0;
        }
      }
    }
  });

  assignOutOfPlace(_outputPower, outputPower);
  return true;
}

/**
 * CV_32FC2 complex input -> CV_32FC2 Polar (mag/phase) output
 * */
bool fftSpectrumToPolar(cv::InputOutputArray spectrum)
{
  if( spectrum.empty() || spectrum.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 input/output spectrum is expected");
    return false;
  }

  static const float safe_min = std::sqrt(std::numeric_limits<float>::min()); // ~1.08e-19f
  static const float safe_max = std::sqrt(std::numeric_limits<float>::max()); // ~1.84e19f;

  const cv::Size size = spectrum.size();

  cv::Mat2f spec = spectrum.getMatRef();
  uint8_t * spec_base = spec.ptr();
  const size_t spec_stride = spec.step;

  parallel_for(0, size.height, [=](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      float * __restrict sp = (float * )(spec_base + y * spec_stride);
      for ( int x = 0; x < size.width; ++x, sp += 2 ) {
        const float re = sp[0];
        const float im = sp[1];
        const float max_val = std::fmax(std::abs(re), std::abs(im));
        if (max_val >= safe_max) {
          sp[0] = std::numeric_limits<float>::max(); // mag
          sp[1] = 0; // phase
        }
        else if (max_val > safe_min ) {
          sp[0] = std::sqrt(re * re + im * im);
          sp[1] = std::atan2(im, re);
        }
        else {
          sp[0] = 0;
          sp[1] = 0;
        }
      }
    }
  });

  return true;
}

/**
 * CV_32FC2 complex input -> CV_32FC2 Polar (mag/phase) output
 * */
bool fftSpectrumToPolar(cv::InputArray _cart, cv::OutputArray _polar)
{
  if( _cart.empty() || _cart.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 complex spectrum is expected on input");
    return false;
  }

  if ( _polar.fixedType() && _polar.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 polar spectrum is expected on output");
    return false;
  }

  if( _polar.fixedSize() && _polar.size() != _cart.size() ) {
    CF_ERROR("Invalid argument: output spectrum fixed size %dx%d does not match input size %dx%d",
        _polar.cols(), _polar.rows(), _cart.cols(), _cart.rows());
    return 0;
  }

  static const float safe_min = std::sqrt(std::numeric_limits<float>::min()); // ~1.08e-19f
  static const float safe_max = std::sqrt(std::numeric_limits<float>::max()); // ~1.84e19f;

  const cv::Size size = _cart.size();

  const cv::Mat2f cart = _cart.getMat();
  const uint8_t * cart_base = cart.ptr();
  const size_t cart_stride = cart.step;

  _polar.create(size, CV_32FC2);
  cv::Mat2f polar = _polar.getMatRef();
  uint8_t * polar_base = polar.ptr();
  const size_t polar_stride = polar.step;

  parallel_for(0, size.height, [=](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      const float * cartp = (const float * )(cart_base + y * cart_stride);
      float * __restrict polarp = (float * )(polar_base + y * polar_stride);

      for ( int x = 0; x < size.width; ++x, cartp += 2, polarp += 2 ) {
        const float re = cartp[0];
        const float im = cartp[1];
        const float max_val = std::fmax(std::abs(re), std::abs(im));
        if (max_val >= safe_max) {
          polarp[0] = std::numeric_limits<float>::max(); // mag
          polarp[1] = 0; // phase
        }
        else if (max_val > safe_min ) {
          polarp[0] = std::sqrt(re * re + im * im);
          polarp[1] = std::atan2(im, re);
        }
        else {
          polarp[0] = 0;
          polarp[1] = 0;
        }
      }
    }
  });

  return true;
}

/**
 * Single-Pass CCS Unpack + Polar Conversion (Magnitude, Phase)
 * Input:  CV_32FC1 CCS Packed Spectrum
 * Output: CV_32FC2 Polar Spectrum (Channel 0: Magnitude, Channel 1: Phase)
 * */
bool fftSpectrumToPolarCCS(cv::InputArray _ccsSpectrum, cv::OutputArray _polarSpectrum, bool centerDC)
{
  if ( _ccsSpectrum.empty() || _ccsSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 CCS packed input spectrum expected");
    return false;
  }
  if ( _polarSpectrum.fixedType() && _polarSpectrum.type() != CV_32FC2 ) {
    CF_ERROR("CV_32FC2 polar output spectrum destination expected");
    return false;
  }

  const int rows = _ccsSpectrum.rows(); // M
  const int cols = _ccsSpectrum.cols(); // N
  const int half_rows = (rows + 1) / 2;
  const int half_cols = (cols + 1) / 2;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  static const float safe_min = std::sqrt(std::numeric_limits<float>::min()); // ~1.08e-19f
  static const float safe_max = std::sqrt(std::numeric_limits<float>::max()); // ~1.84e19f;

  const int shift_y = centerDC ? (rows / 2) : 0;
  const int shift_x = centerDC ? (cols / 2) : 0;

  const cv::Mat1f ccsSpectrum = _ccsSpectrum.getMat();
  const uint8_t * ccs_base = ccsSpectrum.ptr();
  const size_t ccs_stride = ccsSpectrum.step;

  cv::Mat polarSpectrum = createOutOfPlaceSameSize(_ccsSpectrum, _polarSpectrum, CV_32FC2);
  uint8_t * polar_base = polarSpectrum.ptr();
  const size_t polar_stride = polarSpectrum.step;

  parallel_for(0, rows, [=](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {

      const int dst_y = ((y + shift_y) < rows) ? y + shift_y : y + shift_y - rows;
      cv::Vec2f * __restrict polarp = (cv::Vec2f*)(polar_base + dst_y * polar_stride);

      // 1. DC (X = 0)
      if ( true ) {
        const int dst_x = shift_x;
        float re = 0, im = 0;
        if (y == 0) {
          re = *((const float *)(ccs_base + 0 * ccs_stride));
        }
        else if (has_even_rows && y == rows / 2) {
          re = *((const float *)(ccs_base + (rows - 1) * ccs_stride));
        }
        else if (y < half_rows) {
          re = *((const float *)(ccs_base + (2 * y - 1) * ccs_stride));
          im = *((const float *)(ccs_base + (2 * y) * ccs_stride));
        }
        else {
          const int sym_y = rows - y;
          re = *((const float *)(ccs_base + (2 * sym_y - 1) * ccs_stride));
          im = -*((const float *)(ccs_base + (2 * sym_y) * ccs_stride));
        }

        const float max_val = std::fmax(std::abs(re), std::abs(im));
        if (max_val >= safe_max) {
          polarp[dst_x][0] = std::numeric_limits<float>::max(); // mag
          polarp[dst_x][1] = 0;
        }
        else if (max_val > safe_min ) {
          polarp[dst_x][0] = std::sqrt(re * re + im * im);
          polarp[dst_x][1] = std::atan2(im, re);
        }
        else {
          polarp[dst_x][0] = 0;
          polarp[dst_x][1] = 0;
        }
      }

      // 2. Inner columns (0 < X < N/2)
      const float * ccsp = (const float * )(ccs_base + y * ccs_stride);
      const float * ccsp_sym = (const float *)(ccs_base + (y ? (rows - y) : 0 ) * ccs_stride);

      for (int x = 1; x < half_cols; ++x) {
        // Current element (x)
        if ( true ) {
          const int dst_x = ((x + shift_x) < cols) ? x + shift_x : x + shift_x - cols;
          const float re = ccsp[2 * x - 1];
          const float im = ccsp[2 * x];

          const float max_val = std::fmax(std::abs(re), std::abs(im));
          if (max_val >= safe_max) {
            polarp[dst_x][0] = std::numeric_limits<float>::max(); // mag
            polarp[dst_x][1] = 0; // phase
          }
          else if (max_val > safe_min ) {
            polarp[dst_x][0] = std::sqrt(re * re + im * im);
            polarp[dst_x][1] = std::atan2(im, re);
          }
          else {
            polarp[dst_x][0] = 0;
            polarp[dst_x][1] = 0;
          }
        }

        // Symmetrical element (sym_x), conjugation
        if ( true ) {
          const int sym_x = cols - x;
          const int dst_sym_x = ((sym_x + shift_x) < cols) ? sym_x + shift_x : sym_x + shift_x - cols;
          const float re = ccsp_sym[2 * x - 1];
          const float im = -ccsp_sym[2 * x];

          const float max_val = std::fmax(std::abs(re), std::abs(im));
          if (max_val >= safe_max) {
            polarp[dst_sym_x][0] = std::numeric_limits<float>::max(); // mag
            polarp[dst_sym_x][1] = 0; // phase
          }
          else if (max_val > safe_min ) {
            polarp[dst_sym_x][0] = std::sqrt(re * re + im * im);
            polarp[dst_sym_x][1] = std::atan2(im, re);
          }
          else {
            polarp[dst_sym_x][0] = 0;
            polarp[dst_sym_x][1] = 0;
          }
        }
      }

      // 3. Nyquist column X = N/2
      if (has_even_cols) {
        const int last_ccs_col = cols - 1;
        const int x = cols / 2;
        const int dst_x = ((x + shift_x) < cols) ? x + shift_x : x + shift_x - cols;
        float re = 0.0f;
        float im = 0.0f;

        if (y == 0) {
          re = ((const float *)(ccs_base + 0 * ccs_stride))[last_ccs_col];
        }
        else if (has_even_rows && y == rows / 2) {
          re = ((const float *)(ccs_base + (rows - 1) * ccs_stride))[last_ccs_col];
        }
        else if (y < half_rows) {
          re = ((const float *)(ccs_base + (2 * y - 1) * ccs_stride))[last_ccs_col];
          im = ((const float *)(ccs_base + (2 * y) * ccs_stride))[last_ccs_col];
        }
        else {
          const int sym_y = rows - y;
          re = ((const float *)(ccs_base + (2 * sym_y - 1) * ccs_stride))[last_ccs_col];
          im = -((const float *)(ccs_base + (2 * sym_y) * ccs_stride))[last_ccs_col];
        }
        const float max_val = std::fmax(std::abs(re), std::abs(im));
        if (max_val >= safe_max) {
          polarp[dst_x][0] = std::numeric_limits<float>::max(); // mag
          polarp[dst_x][1] = 0; // phase
        }
        else if (max_val > safe_min ) {
          polarp[dst_x][0] = std::sqrt(re * re + im * im);
          polarp[dst_x][1] = std::atan2(im, re);
        }
        else {
          polarp[dst_x][0] = 0;
          polarp[dst_x][1] = 0;
        }
      }
    }
  });

  assignOutOfPlace(_polarSpectrum, polarSpectrum);

  return true;
}

/**
 * CV_32FC2 Polar (mag/phase) input -> CV_32FC2 complex output
 * */
bool fftSpectrumPolarToCart(cv::InputArray _polar, cv::OutputArray _cart)
{
  if( _polar.empty() || _polar.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 polar spectrum is expected on input");
    return false;
  }

  if ( _cart.fixedType() && _cart.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 complex spectrum is expected on output");
    return false;
  }

  if( _cart.fixedSize() && _cart.size() != _polar.size() ) {
    CF_ERROR("Invalid argument: output spectrum fixed size %dx%d does not match input size %dx%d",
        _cart.cols(), _cart.rows(), _polar.cols(), _polar.rows());
    return false;
  }

  const cv::Size size = _polar.size();

  const cv::Mat2f polar = _polar.getMat();
  const uint8_t * polar_base = polar.ptr();
  const size_t polar_stride = polar.step;

  _cart.create(size, CV_32FC2);
  cv::Mat2f cart = _cart.getMatRef();
  uint8_t * cart_base = cart.ptr();
  const size_t cart_stride = cart.step;

  parallel_for(0, size.height, [=](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      const float * polarp = (const float * )(polar_base + y * polar_stride);
      float * __restrict cartp = (float * )(cart_base + y * cart_stride);

      for ( int x = 0; x < size.width; ++x, polarp += 2, cartp += 2 ) {
        const float mag   = polarp[0];
        const float phase = polarp[1];

        if ( mag <= 0.0f ) {
          cartp[0] = 0.0f; // re
          cartp[1] = 0.0f; // im
        }
        else {
          cartp[0] = mag * std::cos(phase);
          cartp[1] = mag * std::sin(phase);
        }
      }
    }
  });

  return true;
}


// DFT Radial Profile for packed OpenCV CCS spectrum module.
// Include corners. The max dimensionless radius at the corner of the frame is sqrt(1^2 + 1^2) = sqrt(2)
bool fftRadialProfileCCS(const cv::Mat1f & ccsSpectrum, cv::Mat1f & outputProfile)
{
  INSTRUMENT_REGION("");

  if( ccsSpectrum.empty() ) {
    return false;
  }

  const int rows = ccsSpectrum.rows;
  const int cols = ccsSpectrum.cols;
  const int cx = cols / 2, cy = rows / 2;
  const int Rmax = (int)(std::sqrt(cx * cx + cy * cy));
  const int numBins = Rmax + 1;
  const float scaleX = float(Rmax * M_SQRT1_2 / cx);
  const float scaleY = float(Rmax * M_SQRT1_2 / cy);

  std::vector<float> globalSum(numBins, 0.0f);
  std::vector<float> globalCount(numBins, 0.0f);
  std::mutex mtx;

  const bool is_even_x = (cols % 2 == 0);
  const bool is_even_y = (rows % 2 == 0);

  const uint8_t * spec_base = ccsSpectrum.ptr();
  const size_t spec_stride = ccsSpectrum.step;

  parallel_for(0, rows, [=, &globalSum, &globalCount, &mtx](const auto & range) {

    std::vector<float> localSum(numBins, 0.0f);
    std::vector<float> localCount(numBins, 0.0f);

    float * __restrict lsump = localSum.data();
    float * __restrict lcountp = localCount.data();

    for( int y = rbegin(range); y < rend(range); ++y ) {
      const float * srcp = (const float * )(spec_base + y * spec_stride);

      // True vertical frequency for outer axes (Intel IPL logic)
      int true_freq_y = 0;
      bool is_pure_real_axis_point = false;
      if (y == 0) {
        true_freq_y = 0; // DC
        is_pure_real_axis_point = true;
      }
      else if (is_even_y && y == rows - 1) {
        true_freq_y = rows / 2; // Vertical Nyquist
        is_pure_real_axis_point = true;
      }
      else {
        // Even rows of the CCS matrix contain Im components;
        // Odd rows contain Re components.
        true_freq_y = ((y & 1) == 0) ? (y / 2) : ((y + 1) / 2);
      }

      // DC(X = 0) Vertical axis
      if ( true ) {
        // Dimensionless dy for vertical axes
        const float dy = true_freq_y * scaleY;
        const int bin = (int)(dy);

        if (is_pure_real_axis_point) {
          // DC or vertical Nyquist — unique isolated real spectral points
          lsump[bin] += std::abs(srcp[0]);
          lcountp[bin] += 1.0f;
        }
        else {
          // Intermediate axis cell (Re or Im). Since the x=0 axis is symmetric
          // only with respect to the left/right half-plane, its weight is 2.
          // Each component (Re and Im) will be added independently during the parallel_for pass.
          lsump[bin] += std::abs(srcp[0]) * 2.0f;
          lcountp[bin] += 2.0f;
        }
      }

      // For internal columns (X = 1 ... half_cols - 1), the physical frequency along Y follows
      // the standard grid of the unshifted spectrum.
      // Each point is complex and has a hidden mirror counterpart in the right (unpacked) part of the spectrum.
      // Therefore, its weight is strictly equal to 2.
      if ( true ) {
        const int half_cols = (cols + 1) / 2;
        const float dy = float((y <= rows / 2) ? y : (rows - y)) * scaleY;
        const float dy2 = dy * dy;

        for (int x = 1; x < half_cols; ++x) {
          const float dx = x * scaleX;
          const int r = (int )(std::sqrt(dx * dx + dy2));
          const int bin = r;
          const float re = srcp[2 * x - 1];
          const float im = srcp[2 * x];
          const float mag = std::sqrt(re * re + im * im);
          lsump[bin] += mag * 2;
          lcountp[bin] += 2;
        }
      }

      // Nyquist column X = N/2 if cols is even, the physical index is cols - 1
      if (is_even_x) {
        // Dimensionless dy for vertical axes
        const int last_ccs_col = cols - 1;
        const float dx = (cols / 2) * scaleX;
        const float dy = true_freq_y * scaleY;
        const float dx2 = dx * dx;
        const float dy2 = dy * dy;
        const int r = (int)(std::sqrt(dx2 + dy2));
        const int bin = r;

        if (is_pure_real_axis_point) {
          // Horizontal (0, N/2) or diagonal (M/2, N/2) Nyquist — purely real points
          lsump[bin] += std::abs(srcp[last_ccs_col]);
          lcountp[bin] += 1.0f;
        }
        else {
          // Intermediate horizontal Nyquist component (broadcast to left/right, weight 2)
          lsump[bin] += std::abs(srcp[last_ccs_col]) * 2.0f;
          lcountp[bin] += 2.0f;
        }
      }
    }

    std::lock_guard<std::mutex> lock(mtx);
    for (int b = 0; b < numBins; ++b) {
      globalSum[b] += lsump[b];
      globalCount[b] += lcountp[b];
    }
  });

  outputProfile.create(1, numBins);
  float * __restrict dstp = outputProfile.ptr<float>(0);
  for( int i = 0; i < numBins; ++i ) {
    dstp[i] = (globalCount[i] > 0.0f) ? (globalSum[i] / globalCount[i]) : 0.0f;
  }

  return true;
}

// DFT Radial Profile for packed OpenCV CCS spectrum power^0.5.
// Include corners. The max dimensionless radius at the corner of the frame is sqrt(1^2 + 1^2) = sqrt(2)
bool fftRadialProfileCCS2(const cv::Mat1f & ccsSpectrum, cv::Mat1f & outputProfile)
{
  INSTRUMENT_REGION("");

  if( ccsSpectrum.empty() ) {
    return false;
  }

  const int rows = ccsSpectrum.rows;
  const int cols = ccsSpectrum.cols;
  const int cx = cols / 2, cy = rows / 2;
  const int Rmax = (int)(std::sqrt(cx * cx + cy * cy));
  const int numBins = Rmax + 1;
  const float scaleX = float(Rmax * M_SQRT1_2 / cx);
  const float scaleY = float(Rmax * M_SQRT1_2 / cy);

  std::vector<float> globalSum(numBins, 0.0f);
  std::vector<float> globalCount(numBins, 0.0f);
  std::mutex mtx;

  const bool is_even_x = (cols % 2 == 0);
  const bool is_even_y = (rows % 2 == 0);

  const uint8_t * spec_base = ccsSpectrum.ptr();
  const size_t spec_stride = ccsSpectrum.step;

  parallel_for(0, rows, [=, &globalSum, &globalCount, &mtx](const auto & range) {

    std::vector<float> localSum(numBins, 0.0f);
    std::vector<float> localCount(numBins, 0.0f);

    float * __restrict lsump = localSum.data();
    float * __restrict lcountp = localCount.data();

    for( int y = rbegin(range); y < rend(range); ++y ) {
      const float * srcp = (const float * )(spec_base + y * spec_stride);

      // True vertical frequency for outer axes (Intel IPL logic)
      int true_freq_y = 0;
      bool is_pure_real_axis_point = false;
      if (y == 0) {
        true_freq_y = 0; // DC
        is_pure_real_axis_point = true;
      }
      else if (is_even_y && y == rows - 1) {
        true_freq_y = rows / 2; // Vertical Nyquist
        is_pure_real_axis_point = true;
      }
      else {
        // Even rows of the CCS matrix contain Im components;
        // Odd rows contain Re components.
        true_freq_y = ((y & 1) == 0) ? (y / 2) : ((y + 1) / 2);
      }

      // DC(X = 0) Vertical axis
      if ( true ) {
        // Dimensionless dy for vertical axes
        const float dy = true_freq_y * scaleY;
        const int bin = (int)(dy);

        if (is_pure_real_axis_point) {
          // DC or vertical Nyquist — unique isolated real spectral points
          lsump[bin] += srcp[0] * srcp[0];
          lcountp[bin] += 1;
        }
        else {
          // Intermediate axis cell (Re or Im). Since the x=0 axis is symmetric
          // only with respect to the left/right half-plane, its weight is 2.
          // Each component (Re and Im) will be added independently during the parallel_for pass.
          lsump[bin] += 2 * srcp[0] * srcp[0];
          lcountp[bin] += 2;
        }
      }

      // For internal columns (X = 1 ... half_cols - 1), the physical frequency along Y follows
      // the standard grid of the unshifted spectrum.
      // Each point is complex and has a hidden mirror counterpart in the right (unpacked) part of the spectrum.
      // Therefore, its weight is strictly equal to 2.
      if ( true ) {
        const int half_cols = (cols + 1) / 2;
        const float dy = float( ((y <= rows / 2) ? y : (rows - y)) * scaleY);
        const float dy2 = dy * dy;

        for (int x = 1; x < half_cols; ++x) {
          const float dx = x * scaleX;
          const int r = (int )(std::sqrt(dx * dx + dy2));
          const int bin = r;
          const float re = srcp[2 * x - 1];
          const float im = srcp[2 * x];
          const float mag = (re * re + im * im);
          lsump[bin] += 2 * mag;
          lcountp[bin] += 2;
        }
      }

      // Nyquist column X = N/2 if cols is even, the physical index is cols - 1
      if (is_even_x) {
        // Dimensionless dy for vertical axes
        const int last_ccs_col = cols - 1;
        const float dx = (cols / 2) * scaleX;
        const float dy = true_freq_y * scaleY;
        const float dx2 = dx * dx;
        const float dy2 = dy * dy;
        const int r = (int)(std::sqrt(dx2 + dy2));
        const int bin = r;

        if (is_pure_real_axis_point) {
          // Horizontal (0, N/2) or diagonal (M/2, N/2) Nyquist — purely real points
          lsump[bin] += srcp[last_ccs_col] * srcp[last_ccs_col];
          lcountp[bin] += 1;
        }
        else {
          // Intermediate horizontal Nyquist component (broadcast to left/right, weight 2)
          lsump[bin] += 2 * srcp[last_ccs_col] * srcp[last_ccs_col];
          lcountp[bin] += 2;
        }
      }
    }

    std::lock_guard<std::mutex> lock(mtx);
    for (int b = 0; b < numBins; ++b) {
      globalSum[b] += lsump[b];
      globalCount[b] += lcountp[b];
    }
  });

  outputProfile.create(1, numBins);
  float * __restrict dstp = outputProfile.ptr<float>(0);
  for( int i = 0; i < numBins; ++i ) {
    dstp[i] = (globalCount[i] > 0.0f) ? std::sqrt(globalSum[i] / globalCount[i]) : 0.0f;
  }

  return true;
}

// DFT Radial Profile for unpacked spectrum module
// Include corners
// The max dimensionless radius at the corner of the frame is sqrt(1^2 + 1^2) = sqrt(2)
// The DC is assumed at center cx = cols / 2,  cy = rows / 2
bool fftRadialProfile(const cv::Mat1f & spectrumModule, cv::Mat1f & outputProfile)
{
  const int rows = spectrumModule.rows;
  const int cols = spectrumModule.cols;
  const int cx = cols / 2, cy = rows / 2;
  const int Rmax = (int)(std::sqrt(cx * cx + cy * cy));
  const int numBins = Rmax + 1;
  const float scaleX = float(Rmax * M_SQRT1_2 / cx);
  const float scaleY = float(Rmax * M_SQRT1_2 / cy);

  std::vector<float> radialSum(numBins, 0.0f);
  std::vector<float> radialCount(numBins, 0.0f);

  for( int y = 0; y <= cy; ++y ) {
    const float dy = (y - cy) * scaleY;
    const float dy2 = dy * dy;

    const float * srcp = spectrumModule[y];
    const int xmax = (y == cy) ? (cx + 1) : spectrumModule.cols;
    for( int x = 0; x < xmax; ++x ) {
      const float dx = (x - cx) *  scaleX;
      const float dx2 = dx * dx;

      // Dimensionless radius of the ellipse:
      // 0.0 at the center, 1.0 at the sides of the matrix, ~1.414 at the corners
      const int w = (y < cy ? 2 : (x == cx ? 1 : 2));
      const int r = (int)(std::sqrt(dx2 + dy2));
      //const int bin = std::clamp(r, 0, numBins - 1);
      const int bin = r;
      radialSum[bin] += srcp[x] * w;
      radialCount[bin] += w;
    }
  }

  outputProfile.create(1, numBins);
  float * __restrict dstp = outputProfile[0];
  for( int i = 0; i < numBins; ++i ) {
    dstp[i] = (float)(radialCount[i] > 0 ? radialSum[i] / radialCount[i] : 0.0f);
  }

  return true;
}


// The DC is assumed at center cx = cols / 2,  cy = rows / 2
void fftRadialProfileToImage(const cv::Mat1f & radialProfile, const cv::Size & outputImageSize,
    cv::Mat1f & outputImage)
{
  const cv::Size & size = outputImageSize;
  const int NBins = radialProfile.cols;

  // For correct bin scaling it is assumed that radial profile
  // was created by fftRadialProfileCCS() or fftRadialProfile()
  const int cx = size.width / 2, cy = size.height / 2;
  const float scaleX = float((NBins - 1) * M_SQRT1_2 / cx);
  const float scaleY = float((NBins - 1) * M_SQRT1_2 / cy);

  outputImage.create(size);

  parallel_for(0, size.height, [=, &radialProfile, &outputImage](const auto & range) {

    const float * bins = radialProfile[0];

    for (int y = rbegin(range); y < rend(range); ++y) {
      float * __restrict dstp = outputImage[y];

      const float dy = (y - cy) * scaleY;
      const float dy2 = dy * dy;

      for (int x = 0; x < size.width; ++x) {
        const float dx = (x - cx) * scaleX;
        const float dx2 = dx * dx;
        const int r = (int)(std::sqrt(dx2 + dy2));
        //const int bin = std::clamp(r, 0, NBins - 1);
        const int bin = r;
        dstp[x] = bins[bin];
      }
    }
  });
}

// Space Isotropic Gaussian
bool fftGenerateGaussianFilter(cv::OutputArray dst, const cv::Size & fftSize, double sigma_space, double gain, bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }


  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const bool inverse = sigma_space < 0;
  if( inverse ) {
    sigma_space = -sigma_space;
  }
  else if( sigma_space == 0 ) {
    sigma_space = 1;
  }

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int cx = w / 2;
  const int cy = h / 2;

  const float sx = float(sigma_space * CV_PI * M_SQRT2 / w);
  const float sy = float(sigma_space * CV_PI * M_SQRT2 / h);

  if ( !inverse ) {
    const float fgain = float(gain);
    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const float dy = (fy - cy) * sy;
        const float dy2 = dy * dy;
        for (int x = 0; x < w; ++x) {
          const int freq_x = centerDC ? x : (x < cx ? x + cx : x - cx);
          const float dx = (freq_x - cx) * sx;
          const float dx2 = dx * dx;
          const float H = std::exp(-(dx2 + dy2));
          dstp[x] = fgain * H;
        }
      }
    });
  }
  else {
    //const float eps = float(1.0 / (gain * gain));
    const float eps = float(1.0 / (gain));

    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const float dy = (fy - cy) * sy;
        const float dy2 = dy * dy;
        for (int x = 0; x < w; ++x) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const float dx = (fx - cx) * sx;
          const float dx2 = dx * dx;
          const float H = std::exp(-(dx2 + dy2));
          dstp[x] = std::sqrt((1.0f + eps) / (H * H + eps));
        }
      }
    });

  }

  return true;
}

// Space Isotropic Moffat parameterized by FWHM
// alpha = fwhm / (2.0 * sqrt(pow(2.0, 1.0 / beta) - 1.0))
// PSF ~ (1 + (r / alpha_space)^2)^(-beta)
bool fftGenerateMoffatFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double fwhm, double beta, double gain,
    bool inverse, bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  if (fwhm <= 0.0) {
    fwhm = 1.0;
  }
  if (beta <= 1.0001) {
    beta = 1.0001;
  }

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int cx = w / 2;
  const int cy = h / 2;

  const double alpha = fwhm / (2.0 * std::sqrt(std::pow(2.0, 1.0 / beta) - 1.0));
  const double sx = alpha * CV_2PI / w;
  const double sy = alpha * CV_2PI / h;

  const double nu = beta - 1.0;
  const double norm_factor = std::pow(2.0, 1.0 - nu) / std::tgamma(nu);
  //const double rmax = (40.0 + 2.0 * nu);

  if ( !inverse ) {
    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const double dy = (fy - cy) * sy;
        const double dy2 = dy * dy;
        for (int x = 0; x < w; ++x) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const double dx = (fx - cx) * sx;
          const double dx2 = dx * dx;
          const double r = std::sqrt(dx2 + dy2);
          const double H = (r > 0.0) ? (norm_factor * std::pow(r, nu) * std::cyl_bessel_k(nu, r))  : 1.0;
          dstp[x] = gain * H;
        }
      }
    });
  }
  else {
    //const double eps = gain > 1 ? 1.0 / (gain * gain - 1) : 0;
    const double eps = 1.0 / (gain * gain);

    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const double dy = (fy - cy) * sy;
        const double dy2 = dy * dy;
        for (int x = 0; x < w; ++x) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const double dx = (fx - cx) * sx;
          const double dx2 = dx * dx;
          const double r = std::sqrt(dx2 + dy2);
          const double H = (r > 0.0) ? (norm_factor * std::pow(r, nu) * std::cyl_bessel_k(nu, r))  : 1.0;
          dstp[x] = std::sqrt((1.0 + eps)/(H * H + eps));
        }
      }
    });
  }

  return true;
}

//// Space Isotropic Moffat parameterized by observed FWHM and target (restoring) FWHM
//// alpha = fwhm / (2.0 * sqrt(pow(2.0, 1.0 / beta) - 1.0))
//// PSF ~ (1 + (r / alpha_space)^2)^(-beta)
bool fftGenerateMoffatFilterTargetFWHM(cv::OutputArray dst, const cv::Size & fftSize,
    double fwhm, double beta, double target_fwhm, double gain,
    bool inverse, bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if ( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  if ( !std::isfinite(fwhm) || fwhm <= 0.0 ) {
    CF_ERROR("Invalid fwhm=%g: must be finite and > 0", fwhm);
    return false;
  }

  if ( !std::isfinite(beta) || beta <= 1.0001 ) {
    CF_ERROR("Invalid beta=%g: must be finite and > 1.0001", beta);
    return false;
  }

  if ( !std::isfinite(target_fwhm) || target_fwhm < 0.0 ) {
    CF_ERROR("Invalid target_fwhm=%g: must be finite and >= 0", target_fwhm);
    return false;
  }

  if ( !std::isfinite(gain) || gain <= 0.0 ) {
    CF_ERROR("Invalid gain=%g: must be finite and > 0", gain);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int cx = w / 2;
  const int cy = h / 2;

  double eff_fwhm = fwhm;
  if ( inverse && target_fwhm > 0.0 ) {
    const double f2 = fwhm * fwhm - target_fwhm * target_fwhm;
    if ( f2 <= 0.0 ) {
      FILTER.setTo(1.0f);
      return true;
    }
    eff_fwhm = std::sqrt(f2);
  }

  const double alpha = eff_fwhm / (2.0 * std::sqrt(std::pow(2.0, 1.0 / beta) - 1.0));
  const double sx = alpha * CV_PI / w;
  const double sy = alpha * CV_PI / h;

  const double nu = beta - 1.0;
  const double norm_factor = std::pow(2.0, 1.0 - nu) / std::tgamma(nu);
  const double rmax = 40.0 + 2.0 * nu;

  if ( !inverse ) {
    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const double dy = (fy - cy) * sy;
        const double dy2 = dy * dy;
        for ( int x = 0; x < w; ++x ) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const double dx = (fx - cx) * sx;
          const double r = std::sqrt(dx * dx + dy2);
          const double H = (r <= 0.0) ? 1.0 :
              ((r > rmax) ? 0.0 : norm_factor * std::pow(r, nu) * std::cyl_bessel_k(nu, r));
          dstp[x] = float(gain * H);
        }
      }
    });
  }
  else {
    const double eps = 1.0 / (gain * gain);
    const double num = 1.0 + eps;

    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const double dy = (fy - cy) * sy;
        const double dy2 = dy * dy;
        for ( int x = 0; x < w; ++x ) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const double dx = (fx - cx) * sx;
          const double r = std::sqrt(dx * dx + dy2);
          const double H = (r <= 0.0) ? 1.0 :
              ((r > rmax) ? 0.0 : norm_factor * std::pow(r, nu) * std::cyl_bessel_k(nu, r));
          dstp[x] = float(std::sqrt(num / (H * H + eps)));
        }
      }
    });
  }

  return true;
}


// Space Isotropic Dual-Moffat (Core + Halo) parameterized by core FWHM and relative halo scale
// PSF_total ~ (1 - halo_weight) * Moffat(fwhm, beta) + halo_weight * Moffat(fwhm * halo_scale, beta2)
bool fftGenerateDualMoffatFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double fwhm, double beta,
    double halo_scale, double beta2, double halo_weight,
    double gain, bool inverse, bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if ( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  if ( fwhm <= 0.0 ) {
    fwhm = 1.0;
  }
  if ( beta <= 1.0001 ) {
    beta = 1.0001;
  }
  if ( halo_scale < 1.0 ) {
    halo_scale = 1.0;
  }
  if ( beta2 <= 1.0001 ) {
    beta2 = 1.0001;
  }

  const double w2 = std::clamp(halo_weight, 0.0, 1.0);
  const double w1 = 1.0 - w2;

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int cx = w / 2;
  const int cy = h / 2;

  // Core parameters (Moffat 1)
  const double alpha1 = fwhm / (2.0 * std::sqrt(std::pow(2.0, 1.0 / beta) - 1.0));
  const double sx1 = alpha1 * CV_2PI / w;
  const double sy1 = alpha1 * CV_2PI / h;
  const double nu1 = beta - 1.0;
  const double norm1 = w1 * std::pow(2.0, 1.0 - nu1) / std::tgamma(nu1);

  // Halo parameters (Moffat 2)
  const double fwhm2 = fwhm * halo_scale;
  const double alpha2 = fwhm2 / (2.0 * std::sqrt(std::pow(2.0, 1.0 / beta2) - 1.0));
  const double sx2 = alpha2 * CV_2PI / w;
  const double sy2 = alpha2 * CV_2PI / h;
  const double nu2 = beta2 - 1.0;
  const double norm2 = w2 * std::pow(2.0, 1.0 - nu2) / std::tgamma(nu2);

  if ( !inverse ) {
    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const double dy_norm = double(fy - cy);

        const double dy1 = dy_norm * sy1;
        const double dy2 = dy_norm * sy2;
        const double dy1_sq = dy1 * dy1;
        const double dy2_sq = dy2 * dy2;

        for ( int x = 0; x < w; ++x ) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const double dx_norm = double(fx - cx);

          const double dx1 = dx_norm * sx1;
          const double r1 = std::sqrt(dx1 * dx1 + dy1_sq);
          const double H1 = (r1 > 0.0) ? (norm1 * std::pow(r1, nu1) * std::cyl_bessel_k(nu1, r1)) : w1;

          double H2 = 0.0;
          if ( w2 > 0.0 ) {
            const double dx2 = dx_norm * sx2;
            const double r2 = std::sqrt(dx2 * dx2 + dy2_sq);
            H2 = (r2 > 0.0) ? (norm2 * std::pow(r2, nu2) * std::cyl_bessel_k(nu2, r2)) : w2;
          }

          dstp[x] = float(gain * (H1 + H2));
        }
      }
    });
  }
  else {
    const double eps = 1.0 / (gain * gain);

    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const double dy_norm = double(fy - cy);

        const double dy1 = dy_norm * sy1;
        const double dy2 = dy_norm * sy2;
        const double dy1_sq = dy1 * dy1;
        const double dy2_sq = dy2 * dy2;

        for ( int x = 0; x < w; ++x ) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const double dx_norm = double(fx - cx);

          const double dx1 = dx_norm * sx1;
          const double r1 = std::sqrt(dx1 * dx1 + dy1_sq);
          const double H1 = (r1 > 0.0) ? (norm1 * std::pow(r1, nu1) * std::cyl_bessel_k(nu1, r1)) : w1;

          double H2 = 0.0;
          if ( w2 > 0.0 ) {
            const double dx2 = dx_norm * sx2;
            const double r2 = std::sqrt(dx2 * dx2 + dy2_sq);
            H2 = (r2 > 0.0) ? (norm2 * std::pow(r2, nu2) * std::cyl_bessel_k(nu2, r2)) : w2;
          }

          const double H = H1 + H2;
          dstp[x] = float(std::sqrt((1.0 + eps) / (H * H + eps)));
        }
      }
    });
  }

  return true;
}

// Space Isotropic Exponential
// PSF ~ exp(-r / lambda_space)
// Lorentz-Cauchy kernel in a cube (analytical spectrum of an exponential)
// Normalized such that when dx=0, dy=0, the value inside the parentheses equals 1.0
bool fftGenerateExponentialFilter(cv::OutputArray dst, const cv::Size & fftSize, double lambda_space, double gain, bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }


  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const bool inverse = lambda_space < 0;
  if( inverse ) {
    lambda_space = -lambda_space;
  }
  else if( lambda_space == 0 ) {
    lambda_space = 1;
  }

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int cx = w / 2;
  const int cy = h / 2;

  // Factor of 2 * PI to convert spatial radius lambda_space into the frequency domain
  const float sx = float(lambda_space * 2.0 * CV_PI / w);
  const float sy = float(lambda_space * 2.0 * CV_PI / h);

  if ( !inverse ) {
    const float fgain = float(gain);
    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const float dy = (fy - cy) * sy;
        const float dy2 = dy * dy;
        for (int x = 0; x < w; ++x) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const float dx = (fx - cx) * sx;
          const float dx2 = dx * dx;
          const float denominator = 1.0f + dx2 + dy2;
          const float H = 1.0f / (denominator * std::sqrt(denominator)); // ^1.5
          dstp[x] = fgain * H;
        }
      }
    });

  }
  else {
    const float eps = float(1.0 / (gain * gain));
    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const float dy = (fy - cy) * sy;
        const float dy2 = dy * dy;
        for (int x = 0; x < w; ++x) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const float dx = (fx - cx) * sx;
          const float dx2 = dx * dx;
          const float denominator = 1.0f + dx2 + dy2;
          const float H = 1.0f / (denominator * std::sqrt(denominator)); // ^1.5
          dstp[x] = std::sqrt((1.f + eps) / (H * H + eps));
        }
      }
    });
  }

  return true;
}

// Isotropic Butterworth: 1.0 / (1.0 + (r / rc)^(n))
bool fftGenerateButterworthFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double rc, int order, double gain,
    bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }


  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const bool inverse = rc < 0;
  if ( inverse ) {
    rc = -rc;
  }

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int cx = w / 2;
  const int cy = h / 2;

  const float sx = float(CV_2PI / w);
  const float sy = float(CV_2PI / h);

  if ( !inverse ) {
    const float fgain = float(gain);
    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float* __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const float dy = (fy - cy) * sy;
        const float dy2 = dy * dy;
        for (int x = 0; x < w; ++x) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const float dx = (fx - cx) * sx;
          const float dx2 = dx * dx;
          const float r = std::sqrt(dx2 + dy2);
          const float H = 1.f / (1.f + std::pow(r / rc, order));
          dstp[x] = fgain * H;
        }
      }
    });
  }
  else {
    const float eps = float(1.0 / (gain * gain));
    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float* __restrict dstp = FILTER[y];
        const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
        const double dy = (fy - cy) * sy;
        const double dy2 = dy * dy;
        for (int x = 0; x < w; ++x) {
          const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
          const double dx = (fx - cx) * sx;
          const double dx2 = dx * dx;
          const double r = std::sqrt(dx2 + dy2);
          const float H = 1.f / (1.f + std::pow(r / rc, order));
          dstp[x] = std::sqrt((1.f + eps) / (H * H + eps));
        }
      }
    });
  }

  return true;
}


/**
 * Space Isotropic Butterworth Band-Pass / Band-Reject Filter.
 *
 * @param fftSize      FFT matrix size.
 * @param grain_size   Central grain size in pixels (spatial).
 * @param grain_band   Grain bandwidth in pixels (spatial spread).
 * @param order        Butterworth filter order (roll-off steepness, n).
 * @param gain         Filtering depth (0.0 - no effect, 1.0 - full effect).
 * @param inverse      true: Grain suppression (Band-Reject), false: Grain isolation/enhancement (Band-Pass).
 * @param centerDC     Output spectrum format.
**/
bool fftGenerateButterworthBandFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double grain_size, double grain_band, int order, double gain,
    bool inverse, bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }


  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int cx = w / 2;
  const int cy = h / 2;

  // Central frequency and bandwidth in radians expressed via the difference between cutoff frequencies
  const int bw_order = 2 * order;
  const float rc = float(CV_2PI / grain_size);
  const float rc_min = float(CV_2PI / (grain_size + 0.5 * grain_band));
  const float rc_max = float(CV_2PI / (grain_size - 0.5 * grain_band));
  const float B = float(1. / ((rc_max - rc_min) * 0.5));
  const float sx = float(CV_2PI / w);
  const float sy = float(CV_2PI / h);
  const float fgain = (float)(gain);

  parallel_for(0, h, [=, &FILTER](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {
      float* __restrict dstp = FILTER[y];
      const int fy = centerDC ? y : (y < cy ? y + cy : y - cy);
      const float dy = (fy - cy) * sy;
      const float dy2 = dy * dy;
      for (int x = 0; x < w; ++x) {
        const int fx = centerDC ? x : (x < cx ? x + cx : x - cx);
        const float dx = (fx - cx) * sx;
        const float dx2 = dx * dx;
        const float r = std::sqrt(dx2 + dy2);
        const float H = 1.f / (1.f + std::pow(std::abs(r - rc) * B, bw_order));
        // Suppression / Boost  mode
        dstp[x] = inverse ? 1.f - fgain * H :  1.f + fgain * H;
      }
    }
  });

  return true;
}


bool fftGenerateLaplacianFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double gain /* =1*/,
    bool centerDC /* =true */)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int h_half = h / 2;
  const int w_half = w / 2;

  const float scaleX = float (CV_2PI / w);
  const float scaleY = float (CV_2PI / h);
  const float cx = float (w / 2.0);
  const float cy = float (h / 2.0);
  const float fgain = float (gain);

  parallel_for(0, h, [=, &FILTER](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {
      float * __restrict dstp = FILTER[y];
      const int fy = centerDC ? y : (y < h_half ? y + h_half : y - h_half);
      const float dy = (fy - cy) * scaleY;
      const float dy2 = dy * dy;
      for (int x = 0; x < w; ++x) {
        const int fx = centerDC ? x : (x < w_half ? x + w_half : x - w_half);
        const float dx = (fx - cx) * scaleX;
        const float dx2 = dx * dx;
        const float dr2 = dx2 + dy2;
        dstp[x] = fgain * dr2;
      }
    }
  });

  return true;
}

bool fftGenerateLaplacianUnsharpFilter(cv::OutputArray dst, const cv::Size & fftSize, double gain, double bwrc, int bworder,
    bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int h_half = h / 2;
  const int w_half = w / 2;

  parallel_for(0, h, [=, &FILTER](const auto & range) {

    const float bworder2 = float (bworder / 2.);
    const float bwrc2 = float (1. / (bwrc * bwrc));
    const float fgain = (float) (gain);

    const float scaleX = float (CV_2PI / w);
    const float scaleY = float (CV_2PI / h);
    const float cx = float (w / 2.0);
    const float cy = float (h / 2.0);

    for (int y = rbegin(range); y < rend(range); ++y) {
      float * __restrict dstp = FILTER[y];
      const int freq_y = centerDC ? y : (y < h_half ? y + h_half : y - h_half);
      const float dy = (freq_y - cy) * scaleY;
      const float dy2 = dy * dy;

      for (int x = 0; x < w; ++x) {
        const int freq_x = centerDC ? x : (x < w_half ? x + w_half : x - w_half);
        const float dx = (freq_x - cx) * scaleX;
        const float dx2 = dx * dx;

        const float dr2 = dx2 + dy2;
        const float v = 1.f + fgain * dr2 / (1.f + std::pow(dr2 * bwrc2, bworder2));
        dstp[x] = v;
      }
    }
  });

  return true;
}

bool fftGenerateRampFilter(cv::OutputArray dst, const cv::Size & fftSize, double gain, bool centerDC)
{
  // Isotropic Gradient
  // The frequency step is tied to the physical dimensions of the matrix
  //    fx = dx / width
  //    fy = dy / height
  // Gradient:
  //    2 * PI * sqrt(fx^2 + fy^2)

  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const float scaleX = float(CV_2PI / fftSize.width);
  const float scaleY = float(CV_2PI / fftSize.height);

  if( centerDC ) {
    const float cx = float(fftSize.width / 2.0);
    const float cy = float(fftSize.height / 2.0);
    const float fgain = float(gain);

    parallel_for(0, fftSize.height, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict dstp = FILTER[y];
        const float dy = (y - cy) * scaleY;
        const float dy2 = dy * dy;
        for (int x = 0; x < fftSize.width; ++x) {
          const float dx = (x - cx) * scaleX;
          const float dx2 = dx * dx;
          const float dr = std::sqrt(dx2 + dy2);
          dstp[x] = fgain * dr;
        }
      }
    });
  }
  else {  // !centerDC

    const int cx = fftSize.width / 2;
    const int cy = fftSize.height / 2;

    parallel_for(0, fftSize.height, [=, &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict dstp = FILTER[y];

        const float dy_val = float((y <= cy) ? y : fftSize.height - y);
        const float dy = dy_val * scaleY;
        const float dy2 = dy * dy;

        for (int x = 0; x < fftSize.width; ++x) {
          const float dx_val = float((x <= cx) ? x : fftSize.width - x);
          const float dx = dx_val * scaleX;
          dstp[x] = std::sqrt(dx * dx + dy2);
        }
      }
    });

    FILTER(0, 0) = 0.0f;
  }

  return true;
}


// Multiplicative Discrete Laplacian Filter for Periodic+Smooth Decomposition
bool fftGenerateDiscreteLaplacianFilter(cv::OutputArray dst, const cv::Size & fftSize, bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const double scaleX = CV_2PI / fftSize.width;
  const double scaleY = CV_2PI / fftSize.height;
  const int cx = centerDC ? fftSize.width / 2 : 0;
  const int cy = centerDC ? fftSize.height / 2 : 0;

  std::vector<double> cosX(fftSize.width);
  std::vector<double> cosY(fftSize.height);

  for (int x = 0; x < fftSize.width; ++x) {
    cosX[x] = std::cos((x - cx) * scaleX);
  }

  for (int y = 0; y < fftSize.height; ++y) {
    cosY[y] = std::cos((y - cy) * scaleY);
  }

  parallel_for(0, fftSize.height,
      [=, cosx = cosX.data(), cosy = cosY.data(), &FILTER](const auto & range) {
      for (int y = rbegin(range); y < rend(range); ++y) {
        float * __restrict dstp = FILTER[y];
        const double cos_y = cosy[y];
        for (int x = 0; x < fftSize.width; ++x) {
          const double denom = 2.0 * (2.0 - cosx[x] - cos_y);
          dstp[x] = float(1.0 / denom);
        }
      }
    });

  FILTER(cy, cx) = 0.f;

  return true;
}


// Space Isotropic Gaussian-Based unsharp mask filter
bool fftGenerateGaussianUnsharpFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double sigma_space, double gain, bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const bool inverse = sigma_space < 0;
  if (inverse) {
    sigma_space = -sigma_space;
  }
  else if (sigma_space == 0) {
    sigma_space = 1;
  }

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int h_half = h / 2;
  const int w_half = w / 2;

  const double cx = w / 2.0;
  const double cy = h / 2.0;
  const double sx = sigma_space * CV_PI * M_SQRT2 / w;
  const double sy = sigma_space * CV_PI * M_SQRT2 / h;

  parallel_for(0, h, [=, &FILTER](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {
      float * __restrict dstp = FILTER[y];
      const int freq_y = centerDC ? y : (y < h_half ? y + h_half : y - h_half);
      const double dy = (freq_y - cy) * sy;
      const double dy2 = dy * dy;

      for (int x = 0; x < w; ++x) {
        const int freq_x = centerDC ? x : (x < w_half ? x + w_half : x - w_half);
        const double dx = (freq_x - cx) * sx;
        const double dx2 = dx * dx;
        const double LPF = std::exp(-(dx2 + dy2));
        const double unsharpHPF = 1.0 + gain * (1.0 - LPF);
        // Unsharp Mask: 1.0 + alpha * (1.0 - LPF)
        dstp[x] = float(inverse ? 1.0 + gain - unsharpHPF : unsharpHPF);
      }
    }
  });

  return true;
}

// Space Isotropic Butterworth-Based unsharp mask filter
bool fftGenerateButterworthUnsharpFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double rc_space, double order, double gain, bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  if (rc_space <= 0.0) {
    rc_space = 1.0;
  }

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int h_half = h / 2;
  const int w_half = w / 2;

  const double rc = CV_2PI / rc_space;
  const double cx = w / 2.0;
  const double cy = h / 2.0;
  const double sx = CV_2PI / w;
  const double sy = CV_2PI / h;

  parallel_for(0, h, [=, &FILTER](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {
      float* __restrict dstp = FILTER[y];
      const int freq_y = centerDC ? y : (y < h_half ? y + h_half : y - h_half);
      const double dy = (freq_y - cy) * sy;
      const double dy2 = dy * dy;

      for (int x = 0; x < w; ++x) {
        const int freq_x = centerDC ? x : (x < w_half ? x + w_half : x - w_half);
        const double dx = (freq_x - cx) * sx;
        const double dx2 = dx * dx;

        const double r2 = dx2 + dy2;
        double butterworthLPF = 1.0;

        if (r2 > 0.0) {
          const double r = std::sqrt(r2);
          butterworthLPF = 1.0 / (1.0 + std::pow(r / rc, order));
        }

        // Unsharp Mask: 1.0 + alpha * (1.0 - LPF)
        dstp[x] = float(1.0 + gain * (1.0 - butterworthLPF));
      }
    }
  });

  return true;
}


/**
 * @brief Generates an inverse frequency-domain cross-shaped filter to suppress rectangular window artifacts.
 *
 * This function constructs a 2D weighting matrix in the frequency domain designed to mitigate
 * spectral leakage ("cross-shaped" or "ray" artifacts) caused by the rectangular boundaries
 * of the input ROI (Region of Interest) during FFT-based cross- or phase correlation.
 * It models the vertical and horizontal leakage profiles and applies Tikhonov regularization
 * to invert the artifact field safely without noise amplification.
 *
 * @param[in]  fftSize   The size of the FFT grid (total dimensions of the spectrum matrix).
 * @param[in]  rectSize  The dimensions of the source rectangular window/ROI causing the leakage.
 * @param[out] dst       Output 2D single-channel matrix (`CV_32FC1`) containing the generated filter.
 * @param[in]  _csigma   Characteristic scale factor controlling the width/decay of the artifact rays.
 * @param[in]  _calpha   Tikhonov regularization parameter. Controls the stability of the inversion
 *                       near the high-amplitude artifact zones (prevents division by zero).
 * @param[in]  centerDC  If true, the DC component (zero frequency) is assumed to be in the center
 *                       of the matrix (shifted FFT). If false, DC is at (0,0).
 *
 * @note Implements multi-threaded generation using `parallel_for` for optimal performance.
 */
void fftGenerateInverseCrossFilter(const cv::Size & fftSize, const cv::Size & rectSize, cv::OutputArray dst,
    double _csigma, double _calpha, bool centerDC)
{
  if( fftSize.width <= 0 || fftSize.height <= 0 || rectSize.width <= 0 || rectSize.height <= 0 ) {
    dst.release();
    return;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f mask = dst.getMatRef();

  const int cx = centerDC ? fftSize.width / 2 : 0;
  const int cy = centerDC ? fftSize.height / 2 : 0;

  const float sigma2 = float(_csigma * _csigma);
  const float alpha2 = float(_calpha * _calpha);
  const float W = float(rectSize.width);
  const float H = float(rectSize.height);
  const float N = float(fftSize.width);
  const float M = float(fftSize.height);

  const float dutyx = float(N)/float(W);
  const float dutyy = float(M)/float(H);
  const float amp_horz_ray = dutyx * dutyx;
  const float amp_vert_ray = dutyy * dutyy;

  const uint8_t * filter_base = mask.ptr();
  const size_t filter_stride = mask.step;

  parallel_for(0, fftSize.height, [=](const auto & range) {
    for( int y = rbegin(range); y < rend(range); ++y ) {
      float * __restrict fltp = (float * )(filter_base + y * filter_stride);

      int dy = std::abs(y - cy);
      if( !centerDC && dy > fftSize.height / 2 ) {
        dy = fftSize.height - dy;
      }

      // The horizontal ray profile depends on the vertical frequency dy
      // The vertical ray profile depends on the horizontal frequency dx
      const float horz_ray_profile = amp_horz_ray / (1.0f + (float(dy * dy) / sigma2));

      for( int x = 0; x < fftSize.width; ++x ) {
        int dx = std::abs(x - cx);
        if( !centerDC && dx > fftSize.width / 2 ) {
          dx = fftSize.width - dx;
        }

        // Total artifact field with Tikhonov regularization
        const float vert_ray_profile = amp_vert_ray / (1.0f + (float(dx * dx) / sigma2));
        const float cross_amplitude = horz_ray_profile + vert_ray_profile - horz_ray_profile * vert_ray_profile;
        fltp[x] = 1.0f / (1.0f + cross_amplitude * cross_amplitude / alpha2);
      }
    }
  });
}


// Space-to-Frequency Drizzle Stack Transfer Filter:
// H(f) = sinc(drizzle_scale * f) * sinc(drop_size * drizzle_scale * f) * sinc(f)
// where f is frequency in cycles per output (accumulator) pixel.
bool fftGenerateDrizzleFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double drizzle_scale, double drop_size, bool includeSrcAperture, bool includeAccAperture,
    double gain, bool inverse,
    bool centerDC)
{
  if ( dst.fixedType() && dst.type() != CV_32FC1 ) {
    CF_ERROR("Bad output fixed type %d. Must be CV_32FC1", dst.type());
    return false;
  }

  if ( dst.fixedSize() && dst.size() != fftSize ) {
    CF_ERROR("Bad output fixed size %dx%d. Must be fftSize=%dx%d", dst.cols(), dst.rows(),
        fftSize.width, fftSize.height);
    return false;
  }

  dst.create(fftSize, CV_32FC1);
  cv::Mat1f FILTER = dst.getMatRef();

  const int w = fftSize.width;
  const int h = fftSize.height;
  const int cx = w / 2;
  const int cy = h / 2;

  const float s = float(drizzle_scale);
  const float p = float(drop_size);
  const float ps = p * s;
  const float inv_w = 1.0f / float(w);
  const float inv_h = 1.0f / float(h);

  std::vector<float> hx(w);
  std::vector<float> hy(h);

  for ( int x = 0; x < w; ++x ) {
    const int fx_idx = centerDC ? x : (x < cx ? x + cx : x - cx);
    const float fx = float(fx_idx - cx) * inv_w;

    float v = 1.0f;
    if ( ps != 0.0f && fx != 0.0f ) {
      const float u = float(CV_PI) * ps * fx;
      v *= std::sin(u) / u;
    }
    if ( includeSrcAperture && s != 0.0f && fx != 0.0f ) {
      const float u = float(CV_PI) * s * fx;
      v *= std::sin(u) / u;
    }
    if ( includeAccAperture && fx != 0.0f ) {
      const float u = float(CV_PI) * fx;
      v *= std::sin(u) / u;
    }
    hx[x] = v;
  }

  for ( int y = 0; y < h; ++y ) {
    const int fy_idx = centerDC ? y : (y < cy ? y + cy : y - cy);
    const float fy = float(fy_idx - cy) * inv_h;

    float v = 1.0f;
    if ( ps != 0.0f && fy != 0.0f ) {
      const float u = float(CV_PI) * ps * fy;
      v *= std::sin(u) / u;
    }
    if ( includeSrcAperture && s != 0.0f && fy != 0.0f ) {
      const float u = float(CV_PI) * s * fy;
      v *= std::sin(u) / u;
    }
    if ( includeAccAperture && fy != 0.0f ) {
      const float u = float(CV_PI) * fy;
      v *= std::sin(u) / u;
    }
    hy[y] = v;
  }

  const float * const hxp = hx.data();
  const float * const hyp = hy.data();

  if ( !inverse ) {
    const float fgain = float(gain);
    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        float * __restrict dstp = FILTER[y];
        const float hy_val = hyp[y];
        for ( int x = 0; x < w; ++x ) {
          dstp[x] = fgain * hxp[x] * hy_val;
        }
      }
    });
  }
  else {
#if 1
    // Inverse form assuming H will always non-neative
    const float eps = float(1.0 / (gain * gain));
    const float num = 1.0f + eps;

    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        float * __restrict dstp = FILTER[y];
        const float hy_val = hyp[y];
        for ( int x = 0; x < w; ++x ) {
          const float H = hxp[x] * hy_val;
          const float W = std::sqrt(num / (H * H + eps));
          dstp[x] = W;
        }
      }
    });
#else
    // Wiener form for negative H somewhere
    const float eps = float(1.0 / gain);

    parallel_for(0, h, [=, &FILTER](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        float * __restrict dstp = FILTER[y];
        const float hy_val = hyp[y];
        for ( int x = 0; x < w; ++x ) {
          const float H = hxp[x] * hy_val;
          dstp[x] =  H / (H * H + eps);
        }
      }
    });
#endif
  }

  return true;
}

/**
 * Analytical computation of the 2D Complex CV_32FC2 spectrum V via 1D DFT of rows and columns.
 * Implements Virginie Moizan decomposition directly into fft domain avoiding extra call to cv::dft().
 * The src must be singke-channel real image
 *
 * The classic way to get the same output is to use cv::dft():
 *   cv::Mat V;
 *   fftCreateVMatrix(SRC, V);
 *   cv::dft(V, V_SPECTRUM, cv::DFT_COMPLEX_OUTPUT);
 */
bool fftComputeVSpectrumComplex(cv::InputArray _src, cv::OutputArray _complexSpectrum)
{
  if( _src.empty() || _src.channels() != 1 ) {
    CF_ERROR("Single-channel input image expected");
    return false;
  }

  const cv::Mat src = _src.getMat();
  const int rows = src.rows;
  const int cols = src.cols;

  // One-dimensional boundary differences
  cv::Mat drow, dcol;
  cv::subtract(src.row(0), src.row(rows - 1), drow, cv::noArray(), CV_32F);
  cv::subtract(src.col(0), src.col(cols - 1), dcol, cv::noArray(), CV_32F);

  // Two complex 1D DFT in CV_32FC2 of size 1 x N and M x 1
  cv::Mat drow_complex, dcol_complex;
  cv::dft(drow, drow_complex, cv::DFT_COMPLEX_OUTPUT);
  cv::dft(dcol, dcol_complex, cv::DFT_COMPLEX_OUTPUT);

  // Precompute trigonometric tables
  std::vector<float> cosx(cols), sinx(cols);
  std::vector<float> cosy(rows), siny(rows);
  for( int y = 0; y < rows; ++y ) {
    cosy[y] = std::cos(y * CV_2PI / rows);
    siny[y] = std::sin(y * CV_2PI / rows);
  }
  for( int x = 0; x < cols; ++x ) {
    cosx[x] = std::cos(x * CV_2PI / cols);
    sinx[x] = std::sin(x * CV_2PI / cols);
  }

  // Output complex 2D CV_32FC2 matrix
  cv::Mat2f V_COMPLEX = createOutOfPlace(_src, _complexSpectrum, rows, cols, CV_32FC2);
  uint8_t * const out_spec_base = V_COMPLEX.ptr();
  const size_t out_spec_stride = V_COMPLEX.step;

  const cv::Vec2f * drow_p = (const cv::Vec2f*) drow_complex.ptr();
  const cv::Vec2f * dcol_p = (const cv::Vec2f*) dcol_complex.ptr();

  const float * cosX = cosx.data();
  const float * cosY = cosy.data();
  const float * sinX = sinx.data();
  const float * sinY = siny.data();

  // Assembly of a complex 2D matrix
  parallel_for(0, rows, [=](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {
      cv::Vec2f * __restrict dstp = (cv::Vec2f*)(out_spec_base + y * out_spec_stride);

      // The contribution of columns dcol depends on the vertical frequency y
      const float re_c = dcol_p[y][0];
      const float im_c = dcol_p[y][1];

      // Vertical shift terms (1 - exp(-j * omega_y))
      const float sRe_Y = 1.0f - cosY[y];
      const float sIm_Y = sinY[y];

      for (int x = 0; x < cols; ++x) {
        // The contribution of rows drow depends on the horizontal frequency x
        const float re_r = drow_p[x][0];
        const float im_r = drow_p[x][1];

        // Horizontal shift terms (1 - exp(-j * omega_x))
        const float sRe_X = 1.0f - cosX[x];
        const float sIm_X = sinX[x];

        // Complex multiplication V = drow(x) * (1 - e^{-j wy}) + dcol(y) * (1 - e^{-j wx})
        // with sign inversion of the imaginary part (sines) to compensate for phase rotation.
        // The row difference contribution is modulated along the Y-axis
        // The column difference contribution is modulated along the X-axis
        const float rx_re = re_r * sRe_Y + im_r * sIm_Y;
        const float rx_im = -re_r * sIm_Y + im_r * sRe_Y;
        const float ry_re = re_c * sRe_X + im_c * sIm_X;
        const float ry_im = -re_c * sIm_X + im_c * sRe_X;

        // Final sum
        dstp[x][0] = rx_re + ry_re;
        dstp[x][1] = rx_im + ry_im;
      }
    }
  });

  // Reset singularity in DC component
  V_COMPLEX(0, 0) = cv::Vec2f(0.0f, 0.0f);

  assignOutOfPlace(_complexSpectrum, V_COMPLEX);

  return true;
}

// Create V-Matrix for Periodic+Smooth Decomposition
void fftCreateVMatrix(cv::InputArray _src, cv::OutputArray _dst)
{
  INSTRUMENT_REGION("");

  const cv::Mat src = _src.getMat();
  const int rows = src.rows;
  const int cols = src.cols;

  // cv::Mat dst = cv::Mat::zeros(src.size(), CV_MAKETYPE(CV_32F, src.channels()));
  cv::Mat dst = createOutOfPlace(_src, _dst, rows, cols, CV_MAKETYPE(CV_32F, src.channels()));
  dst.setTo(cv::Scalar::all(0));

  cv::Mat d;
  cv::subtract(src.row(0), src.row(rows - 1), d, cv::noArray(), CV_32F);
  cv::add(dst.row(0), d, dst.row(0), cv::noArray(), CV_32F);
  cv::subtract(dst.row(rows - 1), d, dst.row(rows - 1), cv::noArray(), CV_32F);

  cv::subtract(src.col(0), src.col(cols - 1), d, cv::noArray(), CV_32F);
  cv::add(dst.col(0), d, dst.col(0), cv::noArray(), CV_32F);
  cv::subtract(dst.col(cols - 1), d, dst.col(cols - 1), cv::noArray(), CV_32F);

  assignOutOfPlace(_dst, dst);
  //_dst.move(dst);
}

// DFT with Periodic + Smooth Decomposition.
// The Inverse Discrete Laplacian Filter VLAP must be prepared before this call.
// const cv::Mat1f VLAP = fftGenerateDiscreteLaplacianFilter(fftSize, false);
// The target fftSize (FFT padding) is defined by the VLAP.size()
bool fftPPSDecomposition(cv::InputArray _src, const cv::Mat1f & VLAP,
    cv::OutputArray P_SPECTRUM, cv::OutputArray S_SPECTRUM,
    cv::OutputArray outputV_SPECTRUM /*= cv::noArray()*/)
{
  if( _src.empty() || _src.channels() != 1 ) {
    CF_ERROR("Single-channel input image expected");
    return false;
  }

  if ( _src.size() != VLAP.size() ) {
    CF_ERROR("Input image size %dx%d not match to VLAP filter size %dx%d",
        _src.cols(), _src.rows(), VLAP.cols, VLAP.rows);
    return false;
  }

  if ( P_SPECTRUM.fixedType() && P_SPECTRUM.type() != CV_32FC2 ) {
    CF_ERROR("CV_32FC2 output P spectrum destination expected");
    return false;
  }

  if ( P_SPECTRUM.fixedSize() && P_SPECTRUM.size() != _src.size() ) {
    CF_ERROR("Output P matrix size %dx%d not match to input image size %dx%d",
        P_SPECTRUM.cols(), P_SPECTRUM.rows(),
        _src.cols(), _src.rows() );
    return false;
  }

  if ( S_SPECTRUM.needed() ) {
    if ( S_SPECTRUM.fixedType() && S_SPECTRUM.type() != CV_32FC2 ) {
      CF_ERROR("CV_32FC2 output S spectrum destination expected");
      return false;
    }
    if ( S_SPECTRUM.fixedSize() && S_SPECTRUM.size() != _src.size() ) {
      CF_ERROR("Output S matrix size %dx%d not match to input image size %dx%d",
          S_SPECTRUM.cols(), S_SPECTRUM.rows(),
          _src.cols(), _src.rows() );
      return false;
    }
  }

  const cv::Size fftSize = VLAP.size();
  const cv::Mat SRC = _src.getMat();
  cv::Mat SRC_SPECTRUM, V_SPECTRUM;

  cv::dft(SRC, SRC_SPECTRUM, cv::DFT_COMPLEX_OUTPUT);
  fftComputeVSpectrumComplex(SRC, V_SPECTRUM);

  if ( S_SPECTRUM.needed() ) {
    fftMulSpectrum(V_SPECTRUM, VLAP, S_SPECTRUM);
    cv::subtract(SRC_SPECTRUM, S_SPECTRUM, P_SPECTRUM);
  }
  else {
    cv::Mat S_SPECTRUM_TMP;
    fftMulSpectrum(V_SPECTRUM, VLAP, S_SPECTRUM_TMP);
    cv::subtract(SRC_SPECTRUM, S_SPECTRUM_TMP, P_SPECTRUM);
  }

  if ( outputV_SPECTRUM.needed() ) {
    outputV_SPECTRUM.move(V_SPECTRUM);
  }

  return true;
}

bool fftPPSDecomposition(cv::InputArray _src, const cv::Mat1f & VLAP,
    std::vector<cv::Mat2f> * P_SPECTRUMS, std::vector<cv::Mat2f> * S_SPECTRUMS)
{
  if( _src.empty() ) {
    CF_ERROR("Single-channel input image expected");
    return false;
  }

  if ( _src.size() != VLAP.size() ) {
    CF_ERROR("Input image size %dx%d not match to VLAP filter size %dx%d",
        _src.cols(), _src.rows(), VLAP.cols, VLAP.rows);
    return false;
  }

  const cv::Size fftSize = VLAP.size();
  const cv::Mat SRC = _src.getMat();
  const int cn = _src.channels();

  std::vector<cv::Mat> src_channels(cn);
  cv::Mat SRC_SPECTRUM, V_SPECTRUM, TMP;

  if ( cn == 1 ) {
    src_channels[0] = SRC;
  }
  else {
    cv::split(SRC, src_channels);
  }

  P_SPECTRUMS->resize(cn);
  if ( S_SPECTRUMS != nullptr ) {
    S_SPECTRUMS->resize(cn);
  }

  for ( int i = 0; i < cn; ++i ) {
    cv::dft(src_channels[i], SRC_SPECTRUM, cv::DFT_COMPLEX_OUTPUT);
    fftComputeVSpectrumComplex(src_channels[i], V_SPECTRUM);

    if ( S_SPECTRUMS != nullptr ) {
      fftMulSpectrumCCS(V_SPECTRUM, VLAP, S_SPECTRUMS->at(i));
      cv::subtract(SRC_SPECTRUM, S_SPECTRUMS->at(i), P_SPECTRUMS->at(i));
    }
    else {
      fftMulSpectrumCCS(V_SPECTRUM, VLAP, TMP);
      cv::subtract(SRC_SPECTRUM, TMP, P_SPECTRUMS->at(i));
    }
  }

  return true;
}

bool fftPPSDecompositionPlanes(const std::vector<cv::Mat> & planes, const cv::Mat1f & VLAP,
    std::vector<cv::Mat2f> * P_SPECTRUMS, std::vector<cv::Mat2f> * S_SPECTRUMS,
    std::vector<cv::Mat2f> * V_SPECTRUMS /*= nullptr*/)
{
  INSTRUMENT_REGION("");

  if( planes.empty() ) {
    CF_ERROR("Input argument is empty");
    return false;
  }

  const cv::Size fftSize = VLAP.size();
  if ( fftSize.empty() ) {
    CF_ERROR("Bad VLAP: empty");
    return false;
  }

  const int cn = (int)planes.size();
  for ( int c = 0; c < cn; ++c ) {
    if ( planes[c].size() != fftSize ) {
      CF_ERROR("Bad image size on plane %d: %dx%d not match to VLAP filter size %dx%d",
          c, planes[c].cols, planes[c].rows, VLAP.cols, VLAP.rows);
      return false;
    }
  }

  P_SPECTRUMS->resize(cn);
  if ( S_SPECTRUMS != nullptr ) {
    S_SPECTRUMS->resize(cn);
  }
  if ( V_SPECTRUMS != nullptr ) {
    V_SPECTRUMS->resize(cn);
  }

  cv::Mat SRC_SPECTRUM, V_SPECTRUM, S_TMP;

  for ( int c = 0; c < cn; ++c ) {
    cv::dft(planes[c], SRC_SPECTRUM, cv::DFT_COMPLEX_OUTPUT);
    if ( V_SPECTRUMS == nullptr ) {
      fftComputeVSpectrumComplex(planes[c], V_SPECTRUM);
    }
    else {
      fftComputeVSpectrumComplex(planes[c], V_SPECTRUMS->at(c));
      V_SPECTRUM = V_SPECTRUMS->at(c);
    }

    if ( S_SPECTRUMS != nullptr ) {
      fftMulSpectrum(V_SPECTRUM, VLAP, S_SPECTRUMS->at(c));
      cv::subtract(SRC_SPECTRUM, S_SPECTRUMS->at(c), P_SPECTRUMS->at(c));
    }
    else {
      fftMulSpectrum(V_SPECTRUM, VLAP, S_TMP);
      cv::subtract(SRC_SPECTRUM, S_TMP, P_SPECTRUMS->at(c));
    }
  }

  return true;
}

void fftCreateEllipticalApodizationWindow(cv::OutputArray _dst, const cv::Size & size, double edgeSize)
{
  _dst.create(size, CV_32FC1);

  cv::Mat1f W = _dst.getMatRef();
  if (edgeSize <= 0.0) {
    W.setTo(1.0f);
    return;
  }

  const float cx = (size.width - 1) / 2.0f;
  const float cy = (size.height - 1) / 2.0f;

  const float A = size.width / 2.0f;
  const float B = size.height / 2.0f;
  const float inv_A2 = 1.0f / (A * A);
  const float inv_B2 = 1.0f / (B * B);

  const float CV_PI_F = 3.1415926535f;
  const float inv_edgeSize = 1.0f / static_cast<float>(edgeSize);

  uint8_t * w_base = W.data;
  const size_t w_stride = W.step;

  parallel_for(0, size.height, [=](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      float * __restrict wp = reinterpret_cast<float *>(w_base + y * w_stride);

      const float dy = y - cy;
      const float dy2 = dy * dy;

      for ( int x = 0; x < size.width; ++x ) {
        const float dx = x - cx;
        const float dx2 = dx * dx;

        const float r_outer2 = dx2 * inv_A2 + dy2 * inv_B2;
        if (r_outer2 >= 1.0f) {
          wp[x] = 0.0f;
          continue;
        }

        const float R = std::sqrt(dx2 + dy2);
        const float inv_R_ext2 = (dx2 * inv_A2 + dy2 * inv_B2) / (R * R + 1e-6f);
        const float R_ext = 1.0f / std::sqrt(inv_R_ext2);
        const float R_int = std::max(0.0f, R_ext - static_cast<float>(edgeSize));

        if ( R <= R_int ) {
          wp[x] = 1.0f;
        }
        else {
          const float d_pixels = R - R_int;
          const float arg = d_pixels * inv_edgeSize * CV_PI_F;
          wp[x] = 0.5f * (1.0f + std::cos(arg));
        }
      }
    }
  });

}

void fftCreateSuperEllipticalApodizationWindow(cv::OutputArray _dst, const cv::Size & size, double edgeSize)
{
  _dst.create(size, CV_32FC1);

  cv::Mat1f W = _dst.getMatRef();
  if (edgeSize <= 0.0) {
    W.setTo(1.0f);
    return;
  }

  const float cx = (size.width - 1) / 2.0f;
  const float cy = (size.height - 1) / 2.0f;

  const float A = size.width / 2.0f;
  const float B = size.height / 2.0f;

  const float inv_A2 = 1.0f / (A * A);
  const float inv_B2 = 1.0f / (B * B);

  const float CV_PI_F = 3.1415926535f;
  const float inv_edgeSize = 1.0f / static_cast<float>(edgeSize);

  uint8_t * w_base = W.data;
  const size_t w_stride = W.step;

  parallel_for(0, size.height, [=](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      float * __restrict wp = reinterpret_cast<float *>(w_base + y * w_stride);

      const float dy = y - cy;
      const float dy2 = dy * dy;
      const float norm_y2 = dy2 * inv_B2;
      const float norm_y4 = norm_y2 * norm_y2; // (y/B)^4

      for ( int x = 0; x < size.width; ++x ) {
        const float dx = x - cx;
        const float dx2 = dx * dx;
        const float norm_x2 = dx2 * inv_A2;
        const float norm_x4 = norm_x2 * norm_x2; // (x/A)^4

        // r_super4 takes the value 1.0 strictly on the boundary of the superellipse
        const float r_super4 = norm_x4 + norm_y4;
        if (r_super4 >= 1.0f) {
          wp[x] = 0.0f;
          continue;
        }

        const float R = std::sqrt(dx2 + dy2);

        // Geometric distance to the boundary of a superellipse
        // Equivalent to taking the 4th root: r_super = sqrt(sqrt(r_super4))
        const float r_super = std::sqrt(std::sqrt(r_super4));
        const float R_ext = R / (r_super + 1e-6f);

        const float R_int = std::max(0.0f, R_ext - static_cast<float>(edgeSize));

        if ( R <= R_int ) {
          wp[x] = 1.0f;
        }
        else {
          const float d_pixels = R - R_int;
          const float arg = d_pixels * inv_edgeSize * CV_PI_F;
          wp[x] = 0.5f * (1.0f + std::cos(arg));
        }
      }
    }
  });
}


/**
 * @brief Generate 2D Tukey apodization window.
 * @param alpha Window shape parameter in the range [0.0, 1.0].
 * @return cv::Mat1f Matrix of type CV_32FC1 with window coefficients ranging from 0.0 to 1.0.
**/
void fftCreateTukeyApodizationWindow(cv::OutputArray _dst, const cv::Size& targetFrameSize, double alpha)
{
  const int N_x = targetFrameSize.width;
  const int N_y = targetFrameSize.height;

  _dst.create(targetFrameSize, CV_32FC1);
  if( (alpha = std::max(0.0, std::min(1.0, alpha))) <= 0.0 ) {
    _dst.setTo(1);
    return;
  }

  std::vector<float> winX(N_x);
  std::vector<float> winY(N_y);

  const double max_i = double(N_x - 1);
  const double max_j = double(N_y - 1);
  const double x_cutoff = alpha * max_i / 2.0;
  const double y_cutoff = alpha * max_j / 2.0;

  for( int i = 0; i < N_x; ++i ) {
    const double t = double(i);
    if( t < x_cutoff ) {
      winX[i] = float(0.5 * (1.0 + std::cos(M_PI * (2.0 * t / (alpha * max_i) - 1.0))));
    }
    else if( t > max_i - x_cutoff ) {
      winX[i] = float(0.5 * (1.0 + std::cos(M_PI * (2.0 * (max_i - t) / (alpha * max_i) - 1.0))));
    }
    else {
      winX[i] = 1.0f;
    }
  }

  for( int j = 0; j < N_y; ++j ) {
    const double t = double(j);
    if( t < y_cutoff ) {
      winY[j] = float(0.5 * (1.0 + std::cos(M_PI * (2.0 * t / (alpha * max_j) - 1.0))));
    }
    else if( t > max_j - y_cutoff ) {
      winY[j] = float(0.5 * (1.0 + std::cos(M_PI * (2.0 * (max_j - t) / (alpha * max_j) - 1.0))));
    }
    else {
      winY[j] = 1.0f;
    }
  }

  cv::Mat1f dst = _dst.getMatRef();
  uint8_t * dst_base = dst.ptr();
  const size_t dst_stride = dst.step;
  const float * wxp = winX.data();
  const float * wyp = winY.data();

  parallel_for(0, targetFrameSize.height,
      [=](const auto & range) {
        for( int y = rbegin(range); y < rend(range); ++y ) {
          float * __restrict dstp = (float * )(dst_base + y * dst_stride);
          const float wy = wyp[y];
          for( int x = 0; x < targetFrameSize.width; ++x ) {
            dstp[x] = wy * wxp[x];
          }
        }
      });
}

/**
 * CV_32FC1 CCS input -> CV_32FC2 Complex output with optional DC centering
 * */
bool fftUnpackCCSSpectrum(cv::InputArray _ccsSpectrum, cv::OutputArray _complexSpectrum, bool centerDC)
{
  if ( _ccsSpectrum.empty() || _ccsSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 CCS packed input spectrum expected");
    return false;
  }
  if ( _complexSpectrum.fixedType() && _complexSpectrum.type() != CV_32FC2 ) {
    CF_ERROR("CV_32FC2 unpacked complex output spectrum destination expected");
    return false;
  }

  const int rows = _ccsSpectrum.rows(); // M
  const int cols = _ccsSpectrum.cols(); // N
  const int half_cols = (cols + 1) / 2;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  const int shift_y = centerDC ? (rows / 2) : 0;
  const int shift_x = centerDC ? (cols / 2) : 0;

  const cv::Mat1f ccsSpectrum = _ccsSpectrum.getMat();
  const uint8_t * ccs_base = ccsSpectrum.ptr();
  const size_t ccs_stride = ccsSpectrum.step;

  cv::Mat2f complexSpectrum = createOutOfPlace(_ccsSpectrum, _complexSpectrum, rows, cols, CV_32FC2);
  uint8_t * cmplx_base = complexSpectrum.ptr();
  const size_t cmplx_stride = complexSpectrum.step;

  parallel_for(0, rows, [=](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {

      // Target row index for current y
      const int dst_y = ((y + shift_y) < rows) ? (y + shift_y) : (y + shift_y - rows);
      cv::Vec2f * __restrict cmplxp = (cv::Vec2f*)(cmplx_base + dst_y * cmplx_stride);

      // Central column DC (X = 0)
      if ( true ) {
        float re = 0.0f, im = 0.0f;
        if (y == 0) {
          re = *((const float *)(ccs_base + 0 * ccs_stride));
        }
        else if (has_even_rows && y == rows / 2) {
          re = *((const float *)(ccs_base + (rows - 1) * ccs_stride));
        }
        else if (y < (rows + 1) / 2) {
          re = *((const float *)(ccs_base + (2 * y - 1) * ccs_stride));
          im = *((const float *)(ccs_base + (2 * y) * ccs_stride));
        }
        else {
          const int sym_y = rows - y;
          re = *((const float *)(ccs_base + (2 * sym_y - 1) * ccs_stride));
          im = -*((const float *)(ccs_base + (2 * sym_y) * ccs_stride));
        }

        // Explicit inlining of X-shift for DC
        const int dst_x = shift_x; // 0 + shift_x is always within [0, cols)
        cmplxp[dst_x] = cv::Vec2f(re, im);
      }

      // Interior columns (0 < X ​​< N/2)
      const float * ccsp = (const float * )(ccs_base + y * ccs_stride);

      const int sym_y = y ? (rows - y) : 0;
      const int dst_y_sym = ((sym_y + shift_y) < rows) ? (sym_y + shift_y) : (sym_y + shift_y - rows);
      cv::Vec2f * __restrict cmplxp_sym = (cv::Vec2f*)(cmplx_base + dst_y_sym * cmplx_stride);

      for (int x = 1; x < half_cols; ++x) {
        const int sym_x = cols - x;

        // Current element
        const int raw_dst_x = x + shift_x;
        const int dst_x = (raw_dst_x < cols) ? raw_dst_x : (raw_dst_x - cols);
        cmplxp[dst_x] = cv::Vec2f(ccsp[2 * x - 1], ccsp[2 * x]);

        // Symmetrical element
        const int raw_dst_sym_x = sym_x + shift_x;
        const int dst_sym_x = (raw_dst_sym_x < cols) ? raw_dst_sym_x : (raw_dst_sym_x - cols);
        cmplxp_sym[dst_sym_x] = cv::Vec2f(ccsp[2 * x - 1], -ccsp[2 * x]);
      }

      // Nyquist column along X (X = N/2) if N is even
      if (has_even_cols) {
        const int last_ccs_col = cols - 1;
        const int x = cols / 2;
        float re = 0.0f, im = 0.0f;

        if (y == 0) {
          re = ((const float *)(ccs_base + 0 * ccs_stride))[last_ccs_col];
        }
        else if (has_even_rows && y == rows / 2) {
          re = ((const float *)(ccs_base + (rows - 1) * ccs_stride))[last_ccs_col];
        }
        else if (y < (rows + 1) / 2) {
          re = ((const float *)(ccs_base + (2 * y - 1) * ccs_stride))[last_ccs_col];
          im = ((const float *)(ccs_base + (2 * y) * ccs_stride))[last_ccs_col];
        }
        else {
          const int sym_y_nyq = rows - y;
          re = ((const float *)(ccs_base + (2 * sym_y_nyq - 1) * ccs_stride))[last_ccs_col];
          im = -((const float *)(ccs_base + (2 * sym_y_nyq) * ccs_stride))[last_ccs_col];
        }

        const int raw_dst_x = x + shift_x;
        const int dst_x = (raw_dst_x < cols) ? raw_dst_x : (raw_dst_x - cols);
        cmplxp[dst_x] = cv::Vec2f(re, im);
      }
    }
  });

  assignOutOfPlace(_complexSpectrum, complexSpectrum);
  return true;
}

/**
 * CV_32FC1 CCS input -> CV_32FC2 Complex output with sign alternating (avoid later fftShift)
 * */
bool fftUnpackCCSSpectrumAlternateSign(cv::InputArray _ccsSpectrum, cv::OutputArray _complexSpectrum)
{
  if( _ccsSpectrum.empty() || _ccsSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 CCS packed input spectrum expected");
    return false;
  }
  if( _complexSpectrum.fixedType() && _complexSpectrum.type() != CV_32FC2 ) {
    CF_ERROR("CV_32FC2 unpacked complex output spectrum destination expected");
    return false;
  }

  const int rows = _ccsSpectrum.rows(); // M
  const int cols = _ccsSpectrum.cols(); // N
  const int half_rows = (rows + 1) / 2;
  const int half_cols = (cols + 1) / 2;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  const cv::Mat1f ccsSpectrum = _ccsSpectrum.getMat();
  const uint8_t * ccs_base = ccsSpectrum.ptr();
  const size_t ccs_stride = ccsSpectrum.step;

//  _complexSpectrum.create(rows, cols, CV_32FC2);
//  cv::Mat2f complexSpectrum = _complexSpectrum.getMatRef();
  cv::Mat2f complexSpectrum = createOutOfPlaceSameSize(_ccsSpectrum, _complexSpectrum, CV_32FC2);
  uint8_t * cmplx_base = complexSpectrum.ptr();
  const size_t cmplx_stride = complexSpectrum.step;

  parallel_for(0, rows, [=](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {
      cv::Vec2f * __restrict cmplxp = (cv::Vec2f*)(cmplx_base + y * cmplx_stride);

      // Sign for current row at position X = 0. Changes at each y-step.
      const int row_sign = (y & 1) ? -1 : 1;

      // DC (X = 0) Packed vertically by IPL table rows
      if (y == 0) {
        const float * ccs_re = (const float *)(ccs_base + 0 * ccs_stride);
        cmplxp[0][0] = ccs_re[0] * row_sign; // ReY_0,0 (DC)
        cmplxp[0][1] = 0.0f;
      }
      else if (has_even_rows && y == rows / 2) {
        const float * ccs_re = (const float *)(ccs_base + (rows - 1) * ccs_stride);
        cmplxp[0][0] = ccs_re[0] * row_sign; // ReY_M/2,0 Vertical Nyquist
        cmplxp[0][1] = 0.0f;
      }
      else if (y < half_rows) {
        const float * ccs_re = (const float *)(ccs_base + (2 * y - 1) * ccs_stride);
        const float * ccs_im = (const float *)(ccs_base + (2 * y) * ccs_stride);
        cmplxp[0][0] = ccs_re[0] * row_sign; // ReY_y,0
        cmplxp[0][1] = ccs_im[0] * row_sign;// ImY_y,0
      }
      else { // y > rows / 2 Lower conjugation half-plane
        const int sym_y = rows - y;
        const float * ccs_re = (const float *)(ccs_base + (2 * sym_y - 1) * ccs_stride);
        const float * ccs_im = (const float *)(ccs_base + (2 * sym_y) * ccs_stride);
        cmplxp[0][0] = ccs_re[0] * row_sign;// ReY_y,0
        cmplxp[0][1] = -ccs_im[0] * row_sign;// ImY_y,0
      }

      // Inner columns iterate up to (cols + 1) / 2 exclusive,
      // so the Nyquist frequency (cols / 2) is not included when cols is even.
      // The left half from the current CCS row, right half from symmetric CCS row
      const float * ccsp = (const float * )(ccs_base + y * ccs_stride);
      const float * ccsp_sym = (const float *)(ccs_base + (y ? (rows - y) : 0 ) * ccs_stride);

      for (int x = 1; x < half_cols; ++x) {
        // The sign alternating along the x-axis depending on the parity of the coordinate.
        const int sym_x = cols - x;
        const int sign_x = (x & 1) ? -row_sign : row_sign;
        const int sign_sym_x = (sym_x & 1) ? -row_sign : row_sign;

        cmplxp[x][0] = ccsp[2 * x - 1] * sign_x;// Re Left
        cmplxp[x][1] = ccsp[2 * x] * sign_x;// Im Left
        cmplxp[sym_x][0] = ccsp_sym[2 * x - 1] * sign_sym_x;// Re Right
        cmplxp[sym_x][1] = -ccsp_sym[2 * x] * sign_sym_x;// Im Right (conjugation)
      }

      // =====================================================================
      // Nyquist column X = N/2 packed vertically in the last column N-1
      // =====================================================================
      if (has_even_cols) {
        const int x = cols / 2;
        const int last_ccs_col = cols - 1;
        const int sign_x = (x & 1) ? -row_sign : row_sign;

        if (y == 0) {
          const float * ccs_re = (const float *)(ccs_base + 0 * ccs_stride);
          cmplxp[x][0] = ccs_re[last_ccs_col] * sign_x; // ReY_0,N/2
          cmplxp[x][1] = 0.0f;
        }
        else if (has_even_rows && y == rows / 2) {
          const float * ccs_re = (const float *)(ccs_base + (rows - 1) * ccs_stride);
          cmplxp[x][0] = ccs_re[last_ccs_col] * sign_x; // ReY_M/2,N/2
          cmplxp[x][1] = 0.0f;
        }
        else if (y < half_rows) {
          const float * ccs_re = (const float *)(ccs_base + (2 * y - 1) * ccs_stride);
          const float * ccs_im = (const float *)(ccs_base + (2 * y) * ccs_stride);
          cmplxp[x][0] = ccs_re[last_ccs_col] * sign_x; // ReY_y,N/2
          cmplxp[x][1] = ccs_im[last_ccs_col] * sign_x;// ImY_y,N/2
        }
        else {
          const int sym_y = rows - y;
          const float * ccs_re = (const float *)(ccs_base + (2 * sym_y - 1) * ccs_stride);
          const float * ccs_im = (const float *)(ccs_base + (2 * sym_y) * ccs_stride);
          cmplxp[x][0] = ccs_re[last_ccs_col] * sign_x;  // ReY_y,N/2
          cmplxp[x][1] = -ccs_im[last_ccs_col] * sign_x;// ImY_y,N/2 complex conjugation
        }
      }
    }
  });

  assignOutOfPlace(_complexSpectrum, complexSpectrum);
  return true;
}


/**
 * CV_32FC2 Complex input -> CV_32FC1 CCS packed output
 * Pack full complex spectrum of the signal into OpenCV CCS format.
 **/
bool fftPackCCSSpectrum(cv::InputArray _complexSpectrum, cv::OutputArray _ccsSpectrum)
{
  if ( _complexSpectrum.empty() || _complexSpectrum.type() != CV_32FC2 ) {
    CF_ERROR("CV_32FC2 complex input spectrum expected");
    return false;
  }
  if ( _ccsSpectrum.fixedType() && _ccsSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 packed CCS output spectrum destination expected");
    return false;
  }

  const int rows = _complexSpectrum.rows(); // M
  const int cols = _complexSpectrum.cols(); // N
  const int half_rows = (rows + 1) / 2;
  const int half_cols = (cols + 1) / 2;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  const cv::Mat2f complexSpectrum = _complexSpectrum.getMat();
  const uint8_t * cmplx_base = complexSpectrum.ptr();
  const size_t cmplx_stride = complexSpectrum.step;

//  _ccsSpectrum.create(rows, cols, CV_32FC1);
//  cv::Mat1f ccsSpectrum = _ccsSpectrum.getMatRef();
  cv::Mat1f ccsSpectrum = createOutOfPlaceSameSize(_complexSpectrum, _ccsSpectrum, CV_32FC1);
  uint8_t * ccs_base = ccsSpectrum.ptr();
  const size_t ccs_stride = ccsSpectrum.step;

  parallel_for(0, rows, [=](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {
      const cv::Vec2f * cmplxp = (const cv::Vec2f*)(cmplx_base + y * cmplx_stride);

      // DC (X = 0) Packed vertically by IPL table rows
      if (y == 0) {
        float * ccs_re = (float *)(ccs_base + 0 * ccs_stride);
        ccs_re[0] = cmplxp[0][0]; // ReY_0,0 (DC is always real)
      }
      else if (has_even_rows && y == rows / 2) {
        float * ccs_re = (float *)(ccs_base + (rows - 1) * ccs_stride);
        ccs_re[0] = cmplxp[0][0]; // ReY_M/2.0 (Vertical Nyquist is also real-valued)
      }
      else if (y < half_rows) {
        float * ccs_re = (float *)(ccs_base + (2 * y - 1) * ccs_stride);
        float * ccs_im = (float *)(ccs_base + (2 * y) * ccs_stride);
        ccs_re[0] = cmplxp[0][0]; // ReY_y,0
        ccs_im[0] = cmplxp[0][1]; // ImY_y,0
      }

      // y > rows / 2: the lower half-plane for X=0 is not written in CCS,
      // since it is fully reconstructed from the upper rows via conjugation.

      // 2. INNER COLUMNS (X = 1 ... half_cols - 1)
      // Linearly packed as Re/Im pairs into physical columns (2*x-1) and (2*x) of the current row y
      float * __restrict ccsp = (float *)(ccs_base + y * ccs_stride);
      for (int x = 1; x < half_cols; ++x) {
        ccsp[2 * x - 1] = cmplxp[x][0]; // Re
        ccsp[2 * x]     = cmplxp[x][1]; // Im
      }

      // 3. Nyquist column X = N/2 (if cols is even)
      // Packed vertically into last physical column (N-1) of the CCS matrix
      if (has_even_cols) {
        const int last_ccs_col = cols - 1;
        const int nq_x = cols / 2;
        if (y == 0) {
          float * __restrict ccs_re = (float *)(ccs_base + 0 * ccs_stride);
          ccs_re[last_ccs_col] = cmplxp[nq_x][0]; // ReY_0,N/2
        }
        else if (has_even_rows && y == rows / 2) {
          float * __restrict ccs_re = (float *)(ccs_base + (rows - 1) * ccs_stride);
          ccs_re[last_ccs_col] = cmplxp[nq_x][0]; // ReY_M/2,N/2
        }
        else if (y < half_rows) {
          float * __restrict ccs_re = (float *)(ccs_base + (2 * y - 1) * ccs_stride);
          float * __restrict ccs_im = (float *)(ccs_base + (2 * y) * ccs_stride);
          ccs_re[last_ccs_col] = cmplxp[nq_x][0]; // ReY_y,N/2
          ccs_im[last_ccs_col] = cmplxp[nq_x][1]; // ImY_y,N/2
        }
        // y > rows / 2: the lower half-plane for Nyquist is likewise shifted downwards.
      }
    }
  });

  assignOutOfPlace(_ccsSpectrum, ccsSpectrum);
  return true;
}

/**
* @brief Performs element-wise multiplication of a complex spectrum by a general-purpose real filter
* @param[in] complexSpectrum Input complex spectrum (size M x N, type CV_32FC2).
* @param[in] filter Real filter (size M x N, type CV_32FC1). Each pixel corresponds to a frequency.
* @param[out] outputComplexSpectrum Output spectrum resulting from the multiplication, in CV_32FC2 complex format.
*/
bool fftMulSpectrum(cv::InputArray _inputComplexSpectrum, const cv::Mat1f & filter,
    cv::OutputArray _outputComplexSpectrum)
{
  INSTRUMENT_REGION("");

  if ( _inputComplexSpectrum.empty() || _inputComplexSpectrum.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 complex spectrum is expected on input");
    return false;
  }

  if ( _outputComplexSpectrum.fixedType() && _outputComplexSpectrum.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 oupyr complex spectrum is expected on output");
    return false;
  }

  if ( _outputComplexSpectrum.fixedSize() && _outputComplexSpectrum.size() != _inputComplexSpectrum.size() ) {
    CF_ERROR("Output complex spectrum fixed size not match to input spectrum size");
    return false;
  }

  if ( filter.size() != _inputComplexSpectrum.size() ) {
    CF_ERROR("Filter size not match to input spectrum size");
    return false;
  }

  const cv::Size fftSize = _inputComplexSpectrum.size();
  const cv::Mat2f srcSpectrum = _inputComplexSpectrum.getMat();
  const uint8_t * src_base = srcSpectrum.ptr();
  const size_t src_stride = srcSpectrum.step;

  _outputComplexSpectrum.create(fftSize, CV_32FC2);
  cv::Mat2f outputSpectrum = _outputComplexSpectrum.getMatRef();
  uint8_t * dst_base = outputSpectrum.ptr();
  const size_t dst_stride = outputSpectrum.step;

  const uint8_t * filter_base = filter.ptr();
  const size_t filter_stride = filter.step;
  parallel_for(0, fftSize.height, [=](const auto & range) {
    for( int y = rbegin(range); y < rend(range); ++y ) {
      const float * fltp = (const float *)(filter_base + y * filter_stride);
      const float * srcp = (const float *)(src_base + y * src_stride);
      float * __restrict dstp = (float *)(dst_base + y * dst_stride);

      for( int x = 0; x < fftSize.width; ++x, ++fltp, srcp += 2, dstp += 2 ) {
        const float w = fltp[0];
        const float re = srcp[0];
        const float im = srcp[1];
        dstp[0] = w * re;
        dstp[1] = w * im;
      }
    }
  });

  return true;
}

/**
* @brief Perform element-wise multiplication of complex spectrum in OpenCV CCS format
*      by a general-purpose real amplitude filter by a
* @param[in] ccsInputSpectrum Input spectrum in OpenCV CCS format (size M x N, type CV_32FC1).
* @param[in] filter Real filter (size M x N, type CV_32FC1).
*      NOT in CSS format!!! Each pixel corresponds to a frequency.
*      DC component is at top left corner at index x = 0, y = 0.
* @param[out] ccsOutputSpectrum Output spectrum resulting from amplitude multiplication, OpenCV CCS format.
*/
bool fftMulSpectrumCCS(cv::InputArray _ccsInputSpectrum, const cv::Mat1f & filter,
    cv::OutputArray _ccsOutputSpectrum)
{
  INSTRUMENT_REGION("");
  if ( _ccsInputSpectrum.empty() || _ccsInputSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("Invalid argument: CV_32FC1 CCS spectrum is expected on input");
    return false;
  }

  if ( filter.size() != _ccsInputSpectrum.size() ) {
    CF_ERROR("Invalid argument: Filter size %dx%d not match to CCS spectrum size %dx%d",
        filter.cols, filter.rows, _ccsInputSpectrum.cols(), _ccsInputSpectrum.rows());
    return false;
  }

  if ( _ccsOutputSpectrum.fixedType() && _ccsOutputSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("Invalid argument: CCS output spectrum of CV_32FC1 type is expected for output");
    return false;
  }

  if( _ccsOutputSpectrum.fixedSize() && _ccsOutputSpectrum.size() != _ccsInputSpectrum.size() ) {
    CF_ERROR("Invalid argument: CCS output spectrum size %dx%d not match to input spectrum size %dx%d",
        _ccsOutputSpectrum.cols(), _ccsOutputSpectrum.rows(),
        _ccsInputSpectrum.cols(), _ccsInputSpectrum.rows());
    return false;
  }

  const cv::Size fftSize = _ccsInputSpectrum.size();
  const int rows = fftSize.height;
  const int cols = fftSize.width;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  const cv::Mat1f srcSpectrum = _ccsInputSpectrum.getMat();
  const uint8_t * src_base = srcSpectrum.ptr();
  const size_t src_stride = srcSpectrum.step;

  const uint8_t * filter_base = filter.ptr();
  const size_t filter_stride = filter.step;

  _ccsOutputSpectrum.create(fftSize, CV_32FC1);
  cv::Mat1f outSpectrum = _ccsOutputSpectrum.getMatRef();
  uint8_t * dst_base = outSpectrum.ptr();
  const size_t dst_stride = outSpectrum.step;

  parallel_for(0, rows, [=](const auto & range) {
    for( int y = rbegin(range); y < rend(range); ++y ) {
      const float * src_p = (const float *)(src_base + y * src_stride);
      const float * flt_p = (const float *)(filter_base + y * filter_stride);
      float * dst_p = (float *)(dst_base + y * dst_stride);

      // DC (X = 0) Packed vertically by frequency (Intel IPL)
      int true_freq_y = 0;
      if (y == 0) {
        true_freq_y = 0;
      }
      else if (has_even_rows && y == rows - 1) {
        true_freq_y = rows / 2;
      }
      else {
        true_freq_y = ((y & 1) == 0) ? (y / 2) : ((y + 1) / 2);
      }

      // Coefficient from the uncompressed filter for current frequency
      const float * flt_true_y = (const float *)(filter_base + true_freq_y * filter_stride);
      dst_p[0] = src_p[0] * flt_true_y[0];

      // INTERNAL COLUMNS (X = 1 ... half_cols - 1)
      // The CCS row strictly corresponds to frequency y; the filter is taken from the current flt_p[x]
      const int half_cols = (cols + 1) / 2;
      for (int x = 1; x < half_cols; ++x) {
        const float k_amplitude = flt_p[x];
        dst_p[2 * x - 1] = src_p[2 * x - 1] * k_amplitude; // Re
        dst_p[2 * x]  = src_p[2 * x] * k_amplitude;     // Im
      }

      // Nyquist column X = N/2 (if cols is even) packed vertically in the last physical CCS column (index = cols - 1)
      // The element last_ccs_col in row `y` is associated with the same vertical frequency `true_freq_y`
      // as the element in column 0 of the same row!
      if (has_even_cols) {
        const int last_ccs_col = cols - 1;
        const int x = cols / 2;
        dst_p[last_ccs_col] = src_p[last_ccs_col] * flt_true_y[x];
      }
    }
  });

  return true;
}


/**
 * @brief Internal worker for DFT with Virginie Moizan Periodic + Smooth decomposition n OpenCV CCS format in single pass.
 * Handles the geometry and uses shared trigonometry tables.
 * Combines boundary edges V-spectrum generation, Laplacian filtering (S), and subtraction (P) in single pass.
 * The target fftSize (FFT padding) is defined by the VLAP.size()
 * The Inverse Discrete Laplacian Filter VLAP must be prepared before this call with centerDC = false.
 *   const cv::Mat1f VLAP = fftGenerateDiscreteLaplacianFilter(fftSize, false);
 *
 * @param[in]  src_pane      Input single-channel real image (CV_32FC1).
 * @param[in]  VLAP          Inverse Laplace filter (size M x N, type CV_32FC1, DC at top-left corner).
 * @param[out] P_SPECTRUM    Output CCS spectrum of the PERIODIC component (size M x N, type CV_32FC1).
 * @param[out] S_SPECTRUM    Output CCS spectrum of the SMOOTH component (size M x N, type CV_32FC1).
**/
static void fftPPSDecompositionCCS2(const cv::Mat & src_plane, const cv::Mat1f & VLAP,
    cv::OutputArray P_SPECTRUM, cv::OutputArray S_SPECTRUM,
    std::vector<float> & cosx, std::vector<float> & sinx,
    std::vector<float> & cosy, std::vector<float> & siny)
{
  const int rows = src_plane.rows;
  const int cols = src_plane.cols;
  const bool is_even_rows = (rows % 2 == 0);
  const bool is_even_x = (cols % 2 == 0);
  const int half_cols = (cols + 1) / 2;

  if( cosy.size() != rows || siny.size() != rows ) {
    cosy.resize(rows), siny.resize(rows);
    for (int y = 0; y < rows; ++y) {
      cosy[y] = std::cos(y * CV_2PI / rows);
      siny[y] = std::sin(y * CV_2PI / rows);
    }
  }

  if( cosx.size() != cols || sinx.size() != cols ) {
    cosx.resize(cols), sinx.resize(cols);
    for( int x = 0; x < cols; ++x ) {
      cosx[x] = std::cos(x * CV_2PI / cols);
      sinx[x] = std::sin(x * CV_2PI / cols);
    }
  }

  // Compute of 1D boundary differences
  cv::Mat drow, dcol;
  cv::subtract(src_plane.row(0), src_plane.row(rows - 1), drow, cv::noArray(), CV_32F);
  cv::subtract(src_plane.col(0), src_plane.col(cols - 1), dcol, cv::noArray(), CV_32F);

  cv::Mat drow_complex, dcol_complex;
  cv::dft(drow, drow_complex, cv::DFT_COMPLEX_OUTPUT);
  cv::dft(dcol, dcol_complex, cv::DFT_COMPLEX_OUTPUT);

  // Compute full src spectrum
  cv::Mat1f SRC_SPECTRUM;
  cv::dft(src_plane, SRC_SPECTRUM, cv::DFT_REAL_OUTPUT);

  P_SPECTRUM.create(rows, cols, CV_32FC1);
  cv::Mat1f P_SPEC = P_SPECTRUM.getMatRef();

  uint8_t * const p_spec_base = P_SPEC.ptr();
  const size_t p_spec_stride = P_SPEC.step;

  cv::Mat1f S_SPEC;
  if ( !S_SPECTRUM.needed() ) {
    S_SPEC.create(rows, cols);
  }
  else {
    S_SPECTRUM.create(rows, cols, CV_32FC1);
    S_SPEC = S_SPECTRUM.getMatRef();
  }

  uint8_t * const s_spec_base = S_SPEC.ptr();
  const size_t s_spec_stride = S_SPEC.step;

  const uint8_t * const src_spec_base = SRC_SPECTRUM.ptr();
  const size_t src_spec_stride = SRC_SPECTRUM.step;

  const uint8_t * const vlap_base = VLAP.ptr();
  const size_t vlap_stride = VLAP.step;

  const cv::Vec2f* drow_p = (const cv::Vec2f*)drow_complex.ptr();
  const cv::Vec2f* dcol_p = (const cv::Vec2f*)dcol_complex.ptr();

  const float * cosX = cosx.data();
  const float * sinX = sinx.data();
  const float * cosY =  cosy.data();
  const float * sinY = siny.data();

  parallel_for(0, rows, [=](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {
      float * __restrict p_p = (float * )(p_spec_base + y * p_spec_stride);
      float * __restrict s_p = (float * )(s_spec_base + y * s_spec_stride);
      const float * src_p = (const float *)(src_spec_base + y * src_spec_stride);
      const float * vlap_p = (const float *)(vlap_base + y * vlap_stride);

      // Vertical DC (X = 0)
      bool is_im_row = false;
      int true_freq_y = 0;
      if (y == 0) {
        true_freq_y = 0;
      }
      else if (is_even_rows && y == rows - 1) {
        true_freq_y = rows / 2;
      }
      else {
        is_im_row = ((y & 1) == 0);
        true_freq_y = is_im_row ? (y / 2) : ((y + 1) / 2);
      }

      const float re_r_0 = drow_p[0][0];
      const float im_r_0 = drow_p[0][1];
      const float rx_re_0 = re_r_0 * (1.0f - cosY[true_freq_y]) + im_r_0 * sinY[true_freq_y];
      const float rx_im_0 = -re_r_0 * sinY[true_freq_y] + im_r_0 * (1.0f - cosY[true_freq_y]);

      const float v_val_0 = is_im_row ? rx_im_0 : rx_re_0;
      const float * vlap_true_y = (const float *)(vlap_base + true_freq_y * vlap_stride);

      s_p[0] = v_val_0 * vlap_true_y[0];
      p_p[0] = src_p[0] - s_p[0];

      // Internal columns (x = 1 ... half_cols - 1)
      const float re_c = dcol_p[y][0];
      const float im_c = dcol_p[y][1];
      const float cY = cosY[y];
      const float sY = sinY[y];

      for (int x = 1; x < half_cols; ++x) {
        const float re_r = drow_p[x][0];
        const float im_r = drow_p[x][1];
        const float cX = cosX[x];
        const float sX = sinX[x];

        // V components to registers
        const float v_re = (re_r * (1.0f - cY) + im_r * sY) + (re_c * (1.0f - cX) + im_c * sX);
        const float v_im = (-re_r * sY + im_r * (1.0f - cY)) + (-re_c * sX + im_c * (1.0f - cX));

        // Laplacian amplitude filter
        const float k_amplitude = vlap_p[x];
        const float s_re = v_re * k_amplitude;
        const float s_im = v_im * k_amplitude;

        s_p[2 * x - 1] = s_re;
        s_p[2 * x]     = s_im;

        // Subtraction from the original spectrum
        p_p[2 * x - 1] = src_p[2 * x - 1] - s_re;
        p_p[2 * x]     = src_p[2 * x]     - s_im;
      }

      // Nyquist column X = N/2 if cols is even, index is cols - 1
      if (is_even_x) {
        const int last_ccs_col = cols - 1;
        const int nq_x = cols / 2;

        const float re_c_nq = dcol_p[true_freq_y][0];
        const float im_c_nq = dcol_p[true_freq_y][1];
        const float ry_re_nq = re_c_nq * 2.0f;
        const float ry_im_nq = im_c_nq * 2.0f;

        const float re_r_nq = drow_p[nq_x][0];
        const float im_r_nq = drow_p[nq_x][1];
        const float rx_re_nq = re_r_nq * (1.0f - cosY[true_freq_y]) + im_r_nq * sinY[true_freq_y];
        const float rx_im_nq = -re_r_nq * sinY[true_freq_y] + im_r_nq * (1.0f - cosY[true_freq_y]);

        const float res_re = rx_re_nq + ry_re_nq;
        const float res_im = rx_im_nq + ry_im_nq;
        const float v_val_nq = is_im_row ? res_im : res_re;

        s_p[last_ccs_col] = v_val_nq * vlap_true_y[nq_x];
        p_p[last_ccs_col] = src_p[last_ccs_col] - s_p[last_ccs_col];
      }
    }
  });

  // DC singularity correction
  S_SPEC(0, 0) = 0.0f;
  P_SPEC(0, 0) = SRC_SPECTRUM(0, 0);
}


/**
* @brief DFT with Virginie Moizan Periodic + Smooth decomposition in OpenCV CCS format.
* Combines V-spectrum generation, Laplacian filtering (S), and subtraction (P) into a single pass.
* The Inverse Discrete Laplacian Filter VLAP must be prepared before this call with centerDC=false.
*   const cv::Mat1f VLAP = fftGenerateDiscreteLaplacianFilter(fftSize, false);
*  The target fftSize (FFT padding) is defined by the VLAP.size()
*
* @param[in]  _src          Input single-channel real image (CV_32FC1).
* @param[in]  VLAP          Inverse Laplace filter (size M x N, type CV_32FC1, DC at top-left corner).
* @param[out] P_SPECTRUM    Output CCS spectrum of the PERIODIC component (size M x N, type CV_32FC1).
* @param[out] S_SPECTRUM    Output CCS spectrum of the SMOOTH component (size M x N, type CV_32FC1).
**/
bool fftPPSDecompositionCCS(cv::InputArray _src, const cv::Mat1f & VLAP,
    cv::OutputArray P_SPECTRUM, cv::OutputArray S_SPECTRUM)
{
  INSTRUMENT_REGION("");

  if( _src.empty() || _src.type() != CV_32FC1 ) {
    CF_ERROR("Single-channel CV_32F input image expected");
    return false;
  }

  const cv::Mat src = _src.getMat();
  if ( src.size() != VLAP.size() ) {
    CF_ERROR("Input image size %dx%d does not match VLAP filter size %dx%d",
        src.cols, src.rows, VLAP.cols, VLAP.rows);
    return false;
  }

  // Trigonometry tables will be initialized inside of the actual worker
  std::vector<float> cosx, sinx, cosy, siny;

  fftPPSDecompositionCCS2(src, VLAP,
      P_SPECTRUM, S_SPECTRUM,
      cosx, sinx,
      cosy, siny);

  return true;
}

bool fftPPSDecompositionCCSPlanes(const std::vector<cv::Mat> & planes, const cv::Mat1f & VLAP,
    std::vector<cv::Mat1f> & P_SPECTRUMS, std::vector<cv::Mat1f> & S_SPECTRUMS)
{
  INSTRUMENT_REGION("");

  if( planes.empty() ) {
    CF_ERROR("No input planes specified");
    return false;
  }

  if( VLAP.empty() ) {
    CF_ERROR("No VLAP filter specified");
    return false;
  }

  const cv::Size fftSize = VLAP.size();
  const int cn = (int)planes.size();
  for( int c = 0; c < cn; ++c ) {
    if( planes[c].size() != fftSize ) {
      CF_ERROR("Bad image size on plane %d: %dx%d not match to VLAP filter size %dx%d",
          c, planes[c].cols, planes[c].rows, VLAP.cols, VLAP.rows);
      return false;
    }
    if( planes[c].type() != CV_32FC1 ) {
      CF_ERROR("Bad input image type on plane %d: %dx%d depth=%d channels=%d. CV_32FC1 image expected",
          c, planes[c].cols, planes[c].rows, planes[c].depth(), planes[c].channels());
      return false;
    }
  }

  // Shared trigonometry tables for all channels will be initialized inside of the actual worker
  std::vector<float> cosx, sinx, cosy, siny;

  P_SPECTRUMS.resize(cn);
  S_SPECTRUMS.resize(cn);

  for( int c = 0; c < cn; ++c ) {
    fftPPSDecompositionCCS2(planes[c], VLAP,
        P_SPECTRUMS[c], S_SPECTRUMS[c],
        cosx, sinx, cosy, siny);
  }

  return true;
}


/**
 * @brief Computes the weighted phase correlation of two whitened spectrums packed in OpenCV CCS format.
 *   Because of CCS is packed format the both vertical and horizontal sizes of spectrums
 *   must be even if filter embeds alternating sign, otherwise incorrect complex conjugation
 *   may happen because the filter becomes not symmetrical.
 *
 *   IN-PLACE Computation is NOT supported, result may be undefined.
 *
 * This function performs element-wise cross-multiplication of two spectra with conjugation of the
 * second spectrum, followed by phase whitening (amplitude normalization) and application of a real bandpass filter.
 * Mathematically, for each frequency it computes: \f$ DST = filter \cdot \frac{S_1 \cdot S_2^*}{|S_1 \cdot S_2^*|} \f$
 *
 * @note The algorithm is optimized for multi-threaded execution (via parallel_for) and operates directly
 * on the packed OpenCV CCS (Complex Conjugate Symmetrical) format. This eliminates redundant memory
 * allocations for full complex matrices.
 *
 * @note **Normalization & Correlation Peak Mechanics:**
 * If the input `filter` is pre-normalized using the L1-norm to unity (i.e., sum(gw) = 1), then the subsequent
 * call to inverse Fourier transform `cv::idft(..., cv::DFT_REAL_OUTPUT)` WITHOUT the `cv::DFT_SCALE` flag
 * will yield a peak value of strictly **1.0** on the autocorrelation map (given a perfect match). This occurs
 * because the \f$1/N\f$ scale introduced by the filter's L1-normalization perfectly cancels out the internal \f$N\f$
 * scaling factor inherent to OpenCV's unscaled IDFT.
 *
 * @param[in] ccsSpectrum1 First input image spectrum in OpenCV CCS format (CV_32FC1, real matrix).
 * @param[in] ccsSpectrum2 Second input image spectrum in OpenCV CCS format (CV_32FC1, real matrix).
 * @param[in] filter Real bandpass filter matrix (frequency weights) matching the size of the input spectra.
 * @param[out] _crossSpectrum Output filtered cross-spectrum in CCS format (CV_32FC1).
 *
 * @return Returns false in case of a size mismatch error.
 */
bool fftPhaseCorrelateWeightedCCS(cv::InputArray _ccsSpectrum1, cv::InputArray _ccsSpectrum2,
    const cv::Mat1f & filter, cv::OutputArray _crossSpectrum)
{
  INSTRUMENT_REGION("");
  if( _ccsSpectrum1.empty() || _ccsSpectrum1.type() != CV_32FC1 ) {
    CF_ERROR("Non-empty CCS packed spectrum 1 of type CV_32FC1 is expected on input");
    return false;
  }
  if( _ccsSpectrum2.empty() || _ccsSpectrum2.type() != CV_32FC1 ) {
    CF_ERROR("Non-empty CCS packed spectrum 2 of type CV_32FC1 is expected on input");
    return false;
  }

  if ( _ccsSpectrum1.size() != _ccsSpectrum2.size() ) {
    CF_ERROR("Sizes of input spectrums %dx%d and %dx%d not match",
        _ccsSpectrum1.cols(), _ccsSpectrum1.rows(),
        _ccsSpectrum2.cols(), _ccsSpectrum2.rows() );
    return false;
  }

  if ( filter.size() != _ccsSpectrum1.size() ) {
    CF_ERROR("Filterr size %dx%d not match to spectrum size %dx%d",
        filter.cols, filter.rows, _ccsSpectrum1.cols(), _ccsSpectrum1.rows() );
    return false;
  }

  if ( _crossSpectrum.fixedType() && _crossSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("Invalid argument: CCS output spectrum of CV_32FC1 type is expected for output");
    return false;
  }

  if( _crossSpectrum.fixedSize() && _crossSpectrum.size() != filter.size() ) {
    CF_ERROR("Invalid argument: CCS output spectrum size %dx%d not match to filyer size %dx%d",
        _crossSpectrum.cols(), _crossSpectrum.rows(),
        filter.cols, filter.rows);
    return false;
  }

  const cv::Size fftSize = filter.size();
  const int rows = fftSize.height;
  const int cols = fftSize.width;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  const cv::Mat1f ccs1 = _ccsSpectrum1.getMat();
  const uint8_t * ccs1_base = ccs1.ptr();
  const size_t ccs1_stride = ccs1.step;

  const cv::Mat1f ccs2 = _ccsSpectrum2.getMat();
  const uint8_t * ccs2_base = ccs2.ptr();
  const size_t ccs2_stride = ccs2.step;

  const uint8_t * flt_base  = filter.ptr();
  const size_t flt_stride  = filter.step;

  _crossSpectrum.create(rows, cols, CV_32FC1);
  cv::Mat1f crossSpectrum = _crossSpectrum.getMatRef();
  uint8_t * cross_base = crossSpectrum.ptr();
  const size_t cross_stride = crossSpectrum.step;

  static constexpr float safe_min =
      std::numeric_limits<float>::min();

  parallel_for(0, rows, [=](const auto & range) {
    for (int y = rbegin(range); y < rend(range); ++y) {
      const float * ccsp1 = (const float *)(ccs1_base + y * ccs1_stride);
      const float * ccsp2 = (const float *)(ccs2_base + y * ccs2_stride);
      const float * fltp  = (const float *)(flt_base  + y * flt_stride);
      float * __restrict cross = (float *)(cross_base + y * cross_stride);

      // DC(X = 0) Vertical 1D CCS according to OpenCV code
      if ( true ) {
        float cross_value = 0.0f;

        if (y == 0) {
          // Pure real DC component (0,0). Single-component whitening.
          const float a1 = ccsp1[0];
          const float a2 = ccsp2[0];
          const float re = a1 * a2;
          const float mag = std::abs(re);
          if (mag > safe_min) {
            const float gw = ((const float *)(flt_base + 0 * flt_stride))[0];
            cross_value = re * gw / mag;
          }
        }
        else if (has_even_rows && y == rows - 1) {
          // Pure real vertical Nyquist (rows/2, 0) in the last row of the CCS.
          const float a1 = ccsp1[0];
          const float a2 = ccsp2[0];
          const float re = a1 * a2;
          const float mag = std::abs(re);
          if (mag > safe_min) {
            const float gw = ((const float *)(flt_base + (rows / 2) * flt_stride))[0];
            cross_value = re * gw / mag;
          }
        }
        else {
          // Intermediate complex frequencies on the X=0 axis.
          // Cross-multiplication with conjugation (like in mulSpectrums)
          const bool is_im_row = ((y & 1) == 0); // Even rows (2,4,6...) store Im
          const int r_idx = is_im_row ? (y - 1) : y;
          const int i_idx = is_im_row ? y : (y + 1);
          const int true_freq_y = (r_idx + 1) / 2;
          const float a1 = ((const float *)(ccs1_base + r_idx * ccs1_stride))[0];
          const float b1 = ((const float *)(ccs1_base + i_idx * ccs1_stride))[0];
          const float a2 = ((const float *)(ccs2_base + r_idx * ccs2_stride))[0];
          const float b2 = ((const float *)(ccs2_base + i_idx * ccs2_stride))[0];
          const float re = (a1 * a2 + b1 * b2);
          const float im = (b1 * a2 - a1 * b2);
          const float mag2 = (re * re + im * im);
          if (mag2 > safe_min) {
            const float mag = std::sqrt(mag2);
            const float gw = ((const float *)(flt_base + true_freq_y * flt_stride))[0];
            cross_value = (is_im_row ? im : re) * gw / mag;
          }
        }

        cross[0] = cross_value;
      }

      // Internal complex columns (X = 1 ... half_cols - 1)
      const int half_cols = (cols + 1) / 2;
      for (int x = 1; x < half_cols; ++x) {
        const float gw = fltp[x];
        const float a1 = ccsp1[2 * x - 1];
        const float b1 = ccsp1[2 * x];
        const float a2 = ccsp2[2 * x - 1];
        const float b2 = ccsp2[2 * x];
        const float re = (a1 * a2 + b1 * b2);
        const float im = (b1 * a2 - a1 * b2);
        const float mag2 = (re * re + im * im);
        if (mag2 > safe_min) {
          const float scale = gw / std::sqrt(mag2);
          cross[2 * x - 1] = re * scale;
          cross[2 * x]     = im * scale;
        }
        else {
          cross[2 * x - 1] = 0.0f;
          cross[2 * x]     = 0.0f;
        }
      }

      // Nyquist column X = N/2 If cols is even, the physical index is cols - 1.
      if (has_even_cols) {
        const int last_ccs_col = cols - 1;
        const int x = cols / 2;
        float cross_value = 0.0f;

        if (y == 0) {
          const float a1 = ccsp1[last_ccs_col];
          const float a2 = ccsp2[last_ccs_col];
          const float re = a1 * a2;
          const float mag = std::abs(re);
          if (mag > safe_min) {
            const float gw = ((const float *)(flt_base + 0 * flt_stride))[x];
            cross_value = re * gw / mag;
          }
        }
        else if (has_even_rows && y == rows - 1) {
          const float a1 = ccsp1[last_ccs_col];
          const float a2 = ccsp2[last_ccs_col];
          const float re = a1 * a2;
          const float mag = std::abs(re);
          if (mag > safe_min) {
            const float gw = ((const float *)(flt_base + (rows / 2) * flt_stride))[x];
            cross_value = re * gw / mag;
          }
        }
        else {
          const bool is_im_row = ((y & 1) == 0);
          const int r_idx = is_im_row ? (y - 1) : y;
          const int i_idx = is_im_row ? y : (y + 1);
          const int true_freq_y = (r_idx + 1) / 2;
          const float a1 = ((const float *)(ccs1_base + r_idx * ccs1_stride))[last_ccs_col];
          const float b1 = ((const float *)(ccs1_base + i_idx * ccs1_stride))[last_ccs_col];
          const float a2 = ((const float *)(ccs2_base + r_idx * ccs2_stride))[last_ccs_col];
          const float b2 = ((const float *)(ccs2_base + i_idx * ccs2_stride))[last_ccs_col];
          const float re = (a1 * a2 + b1 * b2);
          const float im = (b1 * a2 - a1 * b2);
          const float mag2 = (re * re + im * im);
          if (mag2 > safe_min) {
            const float mag = std::sqrt(mag2);
            const float gw = ((const float *)(flt_base + true_freq_y * flt_stride))[x];
            cross_value = (is_im_row ? im : re) * gw / mag;
          }
        }
        cross[last_ccs_col] = cross_value;
      }
    }
  });

  return true;
}

/**
 * @brief Weighted cross correlation of two spectrums packed in OpenCV CCS format.
 *   Because of CCS is packed format the both vertical and horizontal sizes of spectrums
 *   must be even if filter embeds alternating sign, otherwise incorrect complex conjugation
 *   may happen because the filter becomes not symmetrical.
 *
 *  Little crazy code due to some nuances with CCS layout
 */
double fftCrossSpectrumWeightedCCS(cv::InputArray _ccsSpectrum1, cv::InputArray _ccsSpectrum2,
    const cv::Mat1f & filter, cv::OutputArray _crossSpectrum)
{
  INSTRUMENT_REGION("");
  if( _ccsSpectrum1.empty() || _ccsSpectrum1.type() != CV_32FC1 ) {
    CF_ERROR("Non-empty CCS packed spectrum 1 of type CV_32FC1 is expected on input");
    return false;
  }
  if( _ccsSpectrum2.empty() || _ccsSpectrum2.type() != CV_32FC1 ) {
    CF_ERROR("Non-empty CCS packed spectrum 2 of type CV_32FC1 is expected on input");
    return false;
  }

  if ( _ccsSpectrum1.size() != _ccsSpectrum2.size() ) {
    CF_ERROR("Sizes of input spectrums %dx%d and %dx%d not match",
        _ccsSpectrum1.cols(), _ccsSpectrum1.rows(),
        _ccsSpectrum2.cols(), _ccsSpectrum2.rows() );
    return false;
  }

  if ( filter.size() != _ccsSpectrum1.size() ) {
    CF_ERROR("Filterr size %dx%d not match to spectrum size %dx%d",
        filter.cols, filter.rows, _ccsSpectrum1.cols(), _ccsSpectrum1.rows() );
    return false;
  }

  if ( _crossSpectrum.fixedType() && _crossSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("Invalid argument: CCS output spectrum of CV_32FC1 type is expected for output");
    return false;
  }

  if( _crossSpectrum.fixedSize() && _crossSpectrum.size() != filter.size() ) {
    CF_ERROR("Invalid argument: CCS output spectrum size %dx%d not match to filyer size %dx%d",
        _crossSpectrum.cols(), _crossSpectrum.rows(),
        filter.cols, filter.rows);
    return false;
  }

  const cv::Size fftSize = filter.size();
  const int rows = fftSize.height;
  const int cols = fftSize.width;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  const cv::Mat1f ccs1 = _ccsSpectrum1.getMat();
  const uint8_t * ccs1_base = ccs1.ptr();
  const size_t ccs1_stride = ccs1.step;

  const cv::Mat1f ccs2 = _ccsSpectrum2.getMat();
  const uint8_t * ccs2_base = ccs2.ptr();
  const size_t ccs2_stride = ccs2.step;

  const uint8_t * flt_base  = filter.ptr();
  const size_t flt_stride  = filter.step;

  _crossSpectrum.create(rows, cols, CV_32FC1);
  cv::Mat1f crossSpectrum = _crossSpectrum.getMatRef();
  uint8_t * cross_base = crossSpectrum.ptr();
  const size_t cross_stride = crossSpectrum.step;

  alignas(std::hardware_destructive_interference_size)
    std::atomic<double> total_E1(0.0);

  alignas(std::hardware_destructive_interference_size)
    std::atomic<double> total_E2(0.0);

  parallel_for(0, rows, [=, &total_E1, &total_E2](const auto & range) {
    float local_E1 = 0.0f;
    float local_E2 = 0.0f;

    for (int y = rbegin(range); y < rend(range); ++y) {
      const float * ccsp1 = (const float *)(ccs1_base + y * ccs1_stride);
      const float * ccsp2 = (const float *)(ccs2_base + y * ccs2_stride);
      const float * fltp  = (const float *)(flt_base  + y * flt_stride);
      float * __restrict cross = (float *)(cross_base + y * cross_stride);

      // DC(X = 0) Vertical 1D CCS according to OpenCV code
      if ( true ) {
        float cross_value = 0.0f;

        if (y == 0) {
          // Pure real DC component (0,0). Single-component whitening.
          const float gw = ((const float *)(flt_base + 0 * flt_stride))[0];
          const float gw2 = std::abs(gw);
          const float a1 = ccsp1[0];
          const float a2 = ccsp2[0];
          const float re = a1 * a2;
          cross_value = gw * re;
          local_E1 += gw2 * a1 * a1;
          local_E2 += gw2 * a2 * a2;
        }
        else if (has_even_rows && y == rows - 1) {
          // Pure real vertical Nyquist (rows/2, 0) in the last row of the CCS.
          const float gw = ((const float *)(flt_base + (rows / 2) * flt_stride))[0];
          const float gw2 = std::abs(gw);
          const float a1 = ccsp1[0];
          const float a2 = ccsp2[0];
          const float re = a1 * a2;
          cross_value = gw * re;
          local_E1 += 2 * gw2 * a1 * a1;
          local_E2 += 2 * gw2 * a2 * a2;
        }
        else {
          // Intermediate complex frequencies on the X=0 axis.
          // Cross-multiplication with conjugation (like in mulSpectrums)
          const bool is_im_row = ((y & 1) == 0); // Even rows (2,4,6...) store Im
          const int r_idx = is_im_row ? (y - 1) : y;
          const int i_idx = is_im_row ? y : (y + 1);
          const int true_freq_y = (r_idx + 1) / 2;
          const float gw = ((const float *)(flt_base + true_freq_y * flt_stride))[0];
          const float gw2 = std::abs(gw);
          const float a1 = ((const float *)(ccs1_base + r_idx * ccs1_stride))[0];
          const float b1 = ((const float *)(ccs1_base + i_idx * ccs1_stride))[0];
          const float a2 = ((const float *)(ccs2_base + r_idx * ccs2_stride))[0];
          const float b2 = ((const float *)(ccs2_base + i_idx * ccs2_stride))[0];
          const float re = (a1 * a2 + b1 * b2);
          const float im = (b1 * a2 - a1 * b2);
          cross_value = gw * (is_im_row ? im : re);
          local_E1 += gw2 * (a1 * a1 + b1 * b1);
          local_E2 += gw2 * (a2 * a2 + b2 * b2);
        }
        cross[0] = cross_value;
      }

      // Internal complex columns (X = 1 ... half_cols - 1)
      const int half_cols = (cols + 1) / 2;
      for (int x = 1; x < half_cols; ++x) {
        const float gw = fltp[x];
        const float gw2 = std::abs(gw);
        const float a1 = ccsp1[2 * x - 1];
        const float b1 = ccsp1[2 * x];
        const float a2 = ccsp2[2 * x - 1];
        const float b2 = ccsp2[2 * x];
        const float re = (a1 * a2 + b1 * b2);
        const float im = (b1 * a2 - a1 * b2);
        cross[2 * x - 1] = gw * re;
        cross[2 * x]     = gw * im;
        local_E1 += 2 * gw2 * (a1 * a1 + b1 * b1);
        local_E2 += 2 * gw2 * (a2 * a2 + b2 * b2);
      }

      // Nyquist column X = N/2 If cols is even, the physical index is cols - 1.
      if (has_even_cols) {
        const int last_ccs_col = cols - 1;
        const int x = cols / 2;
        float cross_value = 0.0f;

        if (y == 0) {
          const float gw = ((const float *)(flt_base + 0 * flt_stride))[x];
          const float gw2 = std::abs(gw);
          const float a1 = ccsp1[last_ccs_col];
          const float a2 = ccsp2[last_ccs_col];
          const float re = a1 * a2;
          cross_value = gw * re;
          local_E1 += gw2 * a1 * a1;
          local_E2 += gw2 * a2 * a2;
        }
        else if (has_even_rows && y == rows - 1) {
          const float gw = ((const float *)(flt_base + (rows / 2) * flt_stride))[x];
          const float gw2 = std::abs(gw);
          const float a1 = ccsp1[last_ccs_col];
          const float a2 = ccsp2[last_ccs_col];
          const float re = a1 * a2;
          cross_value = gw * re;
          local_E1 += gw2 * a1 * a1;
          local_E2 += gw2 * a2 * a2;
        }
        else {
          const bool is_im_row = ((y & 1) == 0);
          const int r_idx = is_im_row ? (y - 1) : y;
          const int i_idx = is_im_row ? y : (y + 1);
          const int true_freq_y = (r_idx + 1) / 2;
          const float gw = ((const float *)(flt_base + true_freq_y * flt_stride))[x];
          const float gw2 = std::abs(gw);
          const float a1 = ((const float *)(ccs1_base + r_idx * ccs1_stride))[last_ccs_col];
          const float b1 = ((const float *)(ccs1_base + i_idx * ccs1_stride))[last_ccs_col];
          const float a2 = ((const float *)(ccs2_base + r_idx * ccs2_stride))[last_ccs_col];
          const float b2 = ((const float *)(ccs2_base + i_idx * ccs2_stride))[last_ccs_col];
          const float re = (a1 * a2 + b1 * b2);
          const float im = (b1 * a2 - a1 * b2);
          cross_value = gw * (is_im_row ? im : re);
          local_E1 += gw2 * (a1 * a1 + b1 * b1);
          local_E2 += gw2 * (a2 * a2 + b2 * b2);
        }
        cross[last_ccs_col] = cross_value;
      }
    }
    double current1 = total_E1.load(std::memory_order_relaxed);
    while (!total_E1.compare_exchange_weak(current1, current1 + local_E1,
            std::memory_order_relaxed));

    double current2 = total_E2.load(std::memory_order_relaxed);
    while (!total_E2.compare_exchange_weak(current2, current2 + local_E2,
            std::memory_order_relaxed));
  });

  const double imageNorm1 = total_E1.load();
  const double imageNorm2 = total_E2.load();
  const double crossImageNorm = imageNorm1 * imageNorm2;
  return crossImageNorm;
}

/**
* Calculation of the weighted cross-spectrum and energies for complex spectra (CV_32FC2)
*
* @param cmplxSpectrum1  Complex spectrum of the first signal (CV_32FC2)
* @param cmplxSpectrum2  Complex spectrum of the second signal (CV_32FC2)
* @param filter          Real-valued magnitude filter (CV_32FC1) containing G[k]*G[k]
* @param _crossSpectrum  Output complex cross-spectrum (CV_32FC2)
* @return                Product of energies (imageNorm1 * imageNorm2) for normalization
*/
double fftCrossSpectrumWeightedCmplx(
    const cv::Mat2f & cmplxSpectrum1,
    const cv::Mat2f & cmplxSpectrum2,
    const cv::Mat1f & filter,
    cv::OutputArray _crossSpectrum)
{
  if (cmplxSpectrum1.empty() && cmplxSpectrum2.empty()) {
    _crossSpectrum.release();
    return 0;
  }

  if (cmplxSpectrum1.size() != cmplxSpectrum2.size()) {
    CF_ERROR("Bad arguments: Complex spectrum sizes are different");
    return -1;
  }

  const cv::Size fftSize = cmplxSpectrum1.size();
  if (filter.size() != fftSize) {
    CF_ERROR("Bad arguments: Filter size does not match spectrum size");
    return -1;
  }

  _crossSpectrum.create(fftSize, CV_32FC2);
  cv::Mat2f crossSpectrum = _crossSpectrum.getMatRef();

  double total_E1 = 0.0;
  double total_E2 = 0.0;

  for (int y = 0; y < fftSize.height; ++y) {
    const cv::Vec2f * src1 = cmplxSpectrum1.ptr<cv::Vec2f>(y);
    const cv::Vec2f * src2 = cmplxSpectrum2.ptr<cv::Vec2f>(y);
    const float * flt     = filter.ptr<float>(y);
    cv::Vec2f * dst       = crossSpectrum.ptr<cv::Vec2f>(y);

    for (int x = 0; x < fftSize.width; ++x) {
      const float gw = flt[x];

      const float a1 = src1[x][0];
      const float b1 = src1[x][1];

      const float a2 = src2[x][0];
      const float b2 = src2[x][1];

      const float re = (a1 * a2 + b1 * b2) * gw;
      const float im = (b1 * a2 - a1 * b2) * gw;

      dst[x][0] = re;
      dst[x][1] = im;

      total_E1 += (a1 * a1 + b1 * b1) * gw;
      total_E2 += (a2 * a2 + b2 * b2) * gw;
    }
  }

  return total_E1 * total_E2;
}

/**
 * @brief Computes the bandpass-filtered autocorrelation spectrum (energy map) in CCS format.
 *
 * This function performs an in-place-like multiplication of a complex CCS spectrum by a real-valued
 * amplitude filter. It automatically handles the internal layout symmetry of the OpenCV CCS format
 * and eliminates the imaginary components, as the autocorrelation of a real signal is strictly real.
 *
 * @param[in] ccsSpectrum Input spectrum matrix of type CV_32FC1, packed in OpenCV's CCS
 *                        (Complex Conjugate Symmetric) format (e.g., generated by cv::dft with DFT_REAL_OUTPUT).
 *
 * @param[in] filter Precomputed amplitude filter matrix of type CV_32FC1 and of the EXACT SAME SIZE
 *                   as ccsSpectrum.
 *                   CRITICAL LAYOUT REQUIREMENTS:
 *                   - Must be in NORMAL UNPACKED 2D FFT layout (NOT a CCS matrix).
 *                   - Contains only the REAL PLANE (magnitude/amplitude weights).
 *                   - DC component (zero frequency) must be located strictly at the top-left pixel (0,0).
 *                   - High frequencies (Nyquist) must converge toward the center of the matrix (rows/2, cols/2).
 *                   - All 4 quadrants must be explicitly present and symmetric relative to the Nyquist axes.
 *                   - To bake in an embedded fftShift, multiply the filter values by the alternating
 *                     sign mask beforehand during its generation.
 *
 * @param[out] _autoCrossSpectrum Output filtered autocorrelation spectrum matrix of type CV_32FC1
 *                                in CCS format.
 *
 * @return double The total integrated bandpass energy of the filtered spectrum,
 */
double fftAutoCrossSpectrumWeightedCCS(cv::InputArray _ccsSpectrum, const cv::Mat1f & filter,
    cv::OutputArray _autoCrossSpectrum)
{
  if( _ccsSpectrum.empty() || _ccsSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("Non-empty CCS packed input spectrum of type CV_32FC1 is expected");
    return 0;
  }

  if( filter.size() != _ccsSpectrum.size() ) {
    CF_ERROR("Filter size %dx%d does not match spectrum size %dx%d",
        filter.cols, filter.rows, _ccsSpectrum.cols(), _ccsSpectrum.rows());
    return 0;
  }

  if( _autoCrossSpectrum.fixedType() && _autoCrossSpectrum.type() != CV_32FC1 ) {
    CF_ERROR("Invalid argument: CCS output spectrum of CV_32FC1 type is expected for output");
    return 0;
  }

  if( _autoCrossSpectrum.fixedSize() && _autoCrossSpectrum.size() != filter.size() ) {
    CF_ERROR("Invalid argument: CCS output spectrum size %dx%d does not match filter size %dx%d",
        _autoCrossSpectrum.cols(), _autoCrossSpectrum.rows(), filter.cols, filter.rows);
    return 0;
  }

  const cv::Size fftSize = filter.size();
  const int rows = fftSize.height;
  const int cols = fftSize.width;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  const cv::Mat1f ccs = _ccsSpectrum.getMat();
  const uint8_t * ccs_base = ccs.ptr();
  const size_t ccs_stride = ccs.step;

  const uint8_t * flt_base = filter.ptr();
  const size_t flt_stride = filter.step;

  _autoCrossSpectrum.create(rows, cols, CV_32FC1);
  cv::Mat1f autoCrossSpectrum = _autoCrossSpectrum.getMatRef();

  uint8_t * cross_base = autoCrossSpectrum.ptr();
  const size_t cross_stride = autoCrossSpectrum.step;

  alignas(std::hardware_destructive_interference_size)
    std::atomic<float> total_energy(0.0f);

  parallel_for(0, rows, [=, &total_energy](const auto & range) {
    float local_energy = 0.0f;

    for (int y = rbegin(range); y < rend(range); ++y) {
      const float * srcp = (const float *)(ccs_base + y * ccs_stride);
      const float * fltp = (const float *)(flt_base + y * flt_stride);
      float * __restrict cross = (float *)(cross_base + y * cross_stride);

      // X = 0 Pairwise Re/Im parsing by row (OpenCV CCS format)
      if ( true ) {
        float mag2 = 0.0f;

        if (y == 0) {
          // DC component (0,0) — purely real
          const float re = srcp[0];
          const float gw = ((const float *)(flt_base + 0 * flt_stride))[0];
          mag2 = gw * re * re;
          local_energy += mag2 * mag2;
        }
        else if (has_even_rows && y == rows - 1) {
          // Vertical Nyquist (rows/2, 0) — purely real
          const float re = srcp[0];
          const float gw = ((const float *)(flt_base + (rows / 2) * flt_stride))[0];
          mag2 = gw * re * re;
          local_energy += 2 * mag2 * mag2;
        }
        else if ( y & 1 ) {
          // Intermediate frequencies for X-axis = 0. Link the Re row and the Im row.
          // Uneven rows store Re
          const int r_idx = (y + 0);
          const int i_idx = (y + 1);
          const int true_freq_y = (r_idx + 1) / 2;
          const float re = ((const float *)(ccs_base + r_idx * ccs_stride))[0];// Re
          const float im = ((const float *)(ccs_base + i_idx * ccs_stride))[0];// Im
          const float gw = ((const float *)(flt_base + true_freq_y * flt_stride))[0];
          mag2 = gw * (re * re + im * im);
          local_energy += 2 * mag2 * mag2;
        }
        cross[0] = mag2;
      }

      // internal complex columns (X = 1 ... half_cols - 1)
      const int half_cols = (cols + 1) / 2;
      for (int x = 1; x < half_cols; ++x) {
        const float gw = fltp[x];
        const float re = srcp[2 * x - 1];
        const float im = srcp[2 * x];
        const float mag2 = gw * (re * re + im * im);
        local_energy += 2 * mag2 * mag2;
        cross[2 * x - 1] = mag2;
        cross[2 * x] = 0.0f;
      }

      // Nyquist column X = N/2 If cols is even, the physical index is cols - 1.
      if (has_even_cols) {
        const int last_ccs_col = cols - 1;
        const int x = cols / 2;
        float mag2 = 0.0f;

        if (y == 0) {
          const float re = srcp[last_ccs_col];
          const float gw = ((const float *)(flt_base + 0 * flt_stride))[x];
          mag2 = gw * re * re;
        }
        else if (has_even_rows && y == rows - 1) {
          const float re = srcp[last_ccs_col];
          const float gw = ((const float *)(flt_base + (rows / 2) * flt_stride))[x];
          mag2 = re * re * gw;
        }
        else if ( (y & 1)) {
          // Uneven rows store Re
          const int r_idx = (y + 0);
          const int i_idx = (y + 1);
          const int true_freq_y = (r_idx + 1) / 2;
          const float re = ((const float *)(ccs_base + r_idx * ccs_stride))[last_ccs_col];
          const float im = ((const float *)(ccs_base + i_idx * ccs_stride))[last_ccs_col];
          const float gw = ((const float *)(flt_base + true_freq_y * flt_stride))[x];
          mag2 = gw * (re * re + im * im);
        }
        local_energy += mag2 * mag2;
        cross[last_ccs_col] = mag2;
      }
    }

    float current = total_energy.load(std::memory_order_relaxed);
    while (!total_energy.compare_exchange_weak(current, current + local_energy,
            std::memory_order_relaxed));
  });

  return total_energy.load();
}

/**
* @brief Function for automatically determining the position angle from the FFT spectrum module
* @param fftSpectrum Cleaned FFT spectrum (after ppsDecomposition and morphological smoothing)
*       DC is assumed in center fftSize.width / 2, fftSize.height / 2
* @return double Polar axis position angle in degrees [0, 180)
*/
double fftEstimateRadonOrientation(const cv::Mat1f & fftSpectrum,
    cv::OutputArray outputDebugHistogram /*= cv::noArray()*/)
{
  const cv::Size fftSize = fftSpectrum.size();
  const int cx = fftSize.width / 2;
  const int cy = fftSize.height / 2;

  // Step over only the very core (15 px) and
  // take the entire beam up to the mid frequencies (150 px)
  const int Rmin = 5;
  const int Rmax = 0.33 * cx;
  const double Rmin2 = Rmin * Rmin;
  const double Rmax2 = Rmax * Rmax;

  // Resolution of Nyquist histogram
  const int num_bins = std::max(180, cvRound(CV_PI * Rmax));
  const double bin_step = 180.0 / num_bins;

  cv::Mat1f HIST(1, num_bins, 0.0f);
  float * __restrict histp = HIST[0];

  // Scan range
  const int y_start = std::max(0, cy - Rmax);
  const int y_end   = std::min(fftSpectrum.rows, cy + Rmax);
  const int x_start = std::max(0, cx - Rmax);
  const int x_end   = std::min(fftSpectrum.cols, cx + Rmax);

  for (int y = y_start; y < y_end; ++y) {
    const float * srcp = fftSpectrum[y];
    const double dy = y - cy;
    const double dy2 = dy * dy;

    for (int x = x_start; x < x_end; ++x) {
      const double dx = x - cx;
      const double dx2 = dx * dx;
      const double r2 = dx2 + dy2;

      if( r2 >= Rmin2 && r2 <= Rmax2 ) {

        // Collapse symmetric FFT spectrum into a hemisphere [0, 180)
        double angle = std::atan2(dy, dx) * 180.0 / CV_PI;
        if( angle < 0 ) {
          angle += 180;
        }

        const int bin_idx = int(angle / bin_step);
        if( bin_idx >= 0 && bin_idx < num_bins ) {
          //const float w = float(srcp[x] * sqrt(r2));
          const float w = float(srcp[x]);
          histp[bin_idx] += w;
        }
      }
    }
  }

  cv::Mat1f H, Hp;
  double globalMin, globalMax, globalRange;
  cv::Point globalMaxPos;

  const int border = num_bins / 2;
  const cv::Rect roi(border, 0, num_bins, 1);
  const int hksize = 55;
  const int hpksize = 25;

  cv::copyMakeBorder(HIST, H, 0, 0, border, border, cv::BORDER_WRAP);
  cv::GaussianBlur(H, H, cv::Size(hksize, 1), 0, 0);
  cv::GaussianBlur(H, Hp, cv::Size(hpksize, 1), 0, 0);
  cv::subtract(H, Hp, Hp);

  if( outputDebugHistogram.needed() ) {
    cv::transpose(H(roi), outputDebugHistogram);
  }

  cv::minMaxLoc(H(roi), &globalMin, &globalMax, nullptr, &globalMaxPos);
  if( !((globalRange = globalMax - globalMin) > 0) ) {
    return 0;
  }

  const int center = globalMaxPos.x + border;
  double X = center * H(0, center);
  double W = H(0, center);

  for( int i = center - 1; i >= 0 && Hp(0, i) > 0; --i ) {
    const double h = H(0, i);
    X += i * h;
    W += h;
  }
  for( int i = center + 1; i < H.cols && Hp(0, i) > 0; ++i ) {
    const double h = H(0, i);
    X += i * h;
    W += h;
  }

  const double angle = (X / W - border) * bin_step;
  //CF_DEBUG("FFT: angle=%g", angle);

  return angle;
}


/**
 * @brief Computes 2D Phase Coherence map C(w) = Re(S1 * conj(S2)) / (|S1| * |S2|)
 *        between two complex spectra (CV_32FC2).
 *        Output values are in [-1.0, +1.0] (CV_32FC1).
 */
bool fftPhaseCoherence2D(cv::InputArray _cmplxSpectrum1, cv::InputArray _cmplxSpectrum2,
    cv::OutputArray _dst, bool centerDC)
{
  if ( _cmplxSpectrum1.empty() || _cmplxSpectrum1.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 complex spectrum 1 is expected");
    return false;
  }

  if ( _cmplxSpectrum2.empty() || _cmplxSpectrum2.type() != CV_32FC2 ) {
    CF_ERROR("Invalid argument: CV_32FC2 complex spectrum 2 is expected");
    return false;
  }

  if ( _cmplxSpectrum1.size() != _cmplxSpectrum2.size() ) {
    CF_ERROR("Sizes of input spectrums %dx%d and %dx%d do not match",
        _cmplxSpectrum1.cols(), _cmplxSpectrum1.rows(),
        _cmplxSpectrum2.cols(), _cmplxSpectrum2.rows());
    return false;
  }

  if ( _dst.fixedType() && _dst.type() != CV_32FC1 ) {
    CF_ERROR("Invalid argument: CV_32FC1 output destination is expected");
    return false;
  }

  if ( _dst.fixedSize() && _dst.size() != _cmplxSpectrum1.size() ) {
    CF_ERROR("Invalid argument: output fixed size %dx%d does not match input size %dx%d",
        _dst.cols(), _dst.rows(), _cmplxSpectrum1.cols(), _cmplxSpectrum1.rows());
    return false;
  }

  static const float safe_min = std::numeric_limits<float>::min();

  const cv::Size size = _cmplxSpectrum1.size();
  const int rows = size.height;
  const int cols = size.width;
  const int cx = cols / 2;
  const int cy = rows / 2;

  const cv::Mat2f s1 = _cmplxSpectrum1.getMat();
  const cv::Mat2f s2 = _cmplxSpectrum2.getMat();
  const uint8_t * s1_base = s1.ptr();
  const uint8_t * s2_base = s2.ptr();
  const size_t s1_stride = s1.step;
  const size_t s2_stride = s2.step;

  cv::Mat1f dst = createOutOfPlace(_cmplxSpectrum1, _dst, size, CV_32FC1);
  uint8_t * dst_base = dst.ptr();
  const size_t dst_stride = dst.step;

  parallel_for(0, rows, [=](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      const int dst_y = centerDC ? ((y < cy) ? (y + rows - cy) : (y - cy)) : y;
      const float * p1 = (const float *)(s1_base + y * s1_stride);
      const float * p2 = (const float *)(s2_base + y * s2_stride);
      float * __restrict outp = (float *)(dst_base + dst_y * dst_stride);

      for ( int x = 0; x < cols; ++x, p1 += 2, p2 += 2 ) {
        const int dst_x = centerDC ? ((x < cx) ? (x + cols - cx) : (x - cx)) : x;
        const float a1 = p1[0];
        const float b1 = p1[1];
        const float a2 = p2[0];
        const float b2 = p2[1];

        const float mag2 = (a1 * a1 + b1 * b1) * (a2 * a2 + b2 * b2);
        if ( mag2 > safe_min ) {
          outp[dst_x] = (a1 * a2 + b1 * b2) / std::sqrt(mag2);
        }
        else {
          outp[dst_x] = 0.0f;
        }
      }
    }
  });

  assignOutOfPlace(_dst, dst);
  return true;
}

/**
 * @brief Single-pass 2D Phase Coherence map C(w) = Re(S1 * conj(S2)) / (|S1| * |S2|)
 *        directly from two OpenCV CCS packed spectra (CV_32FC1).
 *        Output values are in [-1.0, +1.0] (CV_32FC1).
 */
bool fftPhaseCoherence2DCCS(cv::InputArray _ccsSpectrum1, cv::InputArray _ccsSpectrum2,
    cv::OutputArray _dst, bool centerDC)
{
  if ( _ccsSpectrum1.empty() || _ccsSpectrum1.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 CCS packed input spectrum 1 expected");
    return false;
  }

  if ( _ccsSpectrum2.empty() || _ccsSpectrum2.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 CCS packed input spectrum 2 expected");
    return false;
  }

  if ( _ccsSpectrum1.size() != _ccsSpectrum2.size() ) {
    CF_ERROR("Sizes of input spectrums %dx%d and %dx%d do not match",
        _ccsSpectrum1.cols(), _ccsSpectrum1.rows(),
        _ccsSpectrum2.cols(), _ccsSpectrum2.rows());
    return false;
  }

  if ( _dst.fixedType() && _dst.type() != CV_32FC1 ) {
    CF_ERROR("CV_32FC1 output destination expected");
    return false;
  }

  const int rows = _ccsSpectrum1.rows();
  const int cols = _ccsSpectrum1.cols();
  const int half_rows = (rows + 1) / 2;
  const int half_cols = (cols + 1) / 2;
  const bool has_even_rows = (rows & 1) == 0;
  const bool has_even_cols = (cols & 1) == 0;

  static const float safe_min = std::numeric_limits<float>::min();

  const int shift_y = centerDC ? (rows / 2) : 0;
  const int shift_x = centerDC ? (cols / 2) : 0;

  const cv::Mat1f ccs1 = _ccsSpectrum1.getMat();
  const cv::Mat1f ccs2 = _ccsSpectrum2.getMat();
  const uint8_t * ccs1_base = ccs1.ptr();
  const uint8_t * ccs2_base = ccs2.ptr();
  const size_t ccs1_stride = ccs1.step;
  const size_t ccs2_stride = ccs2.step;

  cv::Mat1f dst = createOutOfPlaceSameSize(_ccsSpectrum1, _dst, CV_32FC1);
  uint8_t * dst_base = dst.ptr();
  const size_t dst_stride = dst.step;

  parallel_for(0, rows, [=](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {

      const int dst_y = ((y + shift_y) < rows) ? (y + shift_y) : (y + shift_y - rows);
      float * __restrict outp = (float *)(dst_base + dst_y * dst_stride);

      // 1. DC column (X = 0)
      if ( true ) {
        const int dst_x = shift_x;
        float a1 = 0.0f, b1 = 0.0f;
        float a2 = 0.0f, b2 = 0.0f;

        if ( y == 0 ) {
          a1 = *((const float *)(ccs1_base + 0 * ccs1_stride));
          a2 = *((const float *)(ccs2_base + 0 * ccs2_stride));
        }
        else if ( has_even_rows && y == rows / 2 ) {
          a1 = *((const float *)(ccs1_base + (rows - 1) * ccs1_stride));
          a2 = *((const float *)(ccs2_base + (rows - 1) * ccs2_stride));
        }
        else if ( y < half_rows ) {
          a1 = *((const float *)(ccs1_base + (2 * y - 1) * ccs1_stride));
          b1 = *((const float *)(ccs1_base + (2 * y) * ccs1_stride));
          a2 = *((const float *)(ccs2_base + (2 * y - 1) * ccs2_stride));
          b2 = *((const float *)(ccs2_base + (2 * y) * ccs2_stride));
        }
        else {
          const int sym_y = rows - y;
          a1 = *((const float *)(ccs1_base + (2 * sym_y - 1) * ccs1_stride));
          b1 = -*((const float *)(ccs1_base + (2 * sym_y) * ccs1_stride));
          a2 = *((const float *)(ccs2_base + (2 * sym_y - 1) * ccs2_stride));
          b2 = -*((const float *)(ccs2_base + (2 * sym_y) * ccs2_stride));
        }

        const float mag2 = (a1 * a1 + b1 * b1) * (a2 * a2 + b2 * b2);
        outp[dst_x] = (mag2 > safe_min) ? ((a1 * a2 + b1 * b2) / std::sqrt(mag2)) : 0.0f;
      }

      // 2. Inner columns (0 < X < N/2)
      const float * ccsp1 = (const float *)(ccs1_base + y * ccs1_stride);
      const float * ccsp2 = (const float *)(ccs2_base + y * ccs2_stride);
      const float * ccsp1_sym = (const float *)(ccs1_base + (y ? (rows - y) : 0) * ccs1_stride);
      const float * ccsp2_sym = (const float *)(ccs2_base + (y ? (rows - y) : 0) * ccs2_stride);

      for ( int x = 1; x < half_cols; ++x ) {
        // Current element (x)
        if ( true ) {
          const int dst_x = ((x + shift_x) < cols) ? (x + shift_x) : (x + shift_x - cols);
          const float a1 = ccsp1[2 * x - 1];
          const float b1 = ccsp1[2 * x];
          const float a2 = ccsp2[2 * x - 1];
          const float b2 = ccsp2[2 * x];
          const float mag2 = (a1 * a1 + b1 * b1) * (a2 * a2 + b2 * b2);
          outp[dst_x] = (mag2 > safe_min) ? ((a1 * a2 + b1 * b2) / std::sqrt(mag2)) : 0.0f;
        }

        // Symmetrical element (sym_x)
        if ( true ) {
          const int sym_x = cols - x;
          const int dst_sym_x = ((sym_x + shift_x) < cols) ? (sym_x + shift_x) : (sym_x + shift_x - cols);
          const float a1 = ccsp1_sym[2 * x - 1];
          const float b1 = -ccsp1_sym[2 * x];
          const float a2 = ccsp2_sym[2 * x - 1];
          const float b2 = -ccsp2_sym[2 * x];
          const float mag2 = (a1 * a1 + b1 * b1) * (a2 * a2 + b2 * b2);
          outp[dst_sym_x] = (mag2 > safe_min) ? ((a1 * a2 + b1 * b2) / std::sqrt(mag2)) : 0.0f;
        }
      }

      // 3. Nyquist column X = N/2
      if ( has_even_cols ) {
        const int last_ccs_col = cols - 1;
        const int x = cols / 2;
        const int dst_x = ((x + shift_x) < cols) ? (x + shift_x) : (x + shift_x - cols);
        float a1 = 0.0f, b1 = 0.0f;
        float a2 = 0.0f, b2 = 0.0f;

        if ( y == 0 ) {
          a1 = ((const float *)(ccs1_base + 0 * ccs1_stride))[last_ccs_col];
          a2 = ((const float *)(ccs2_base + 0 * ccs2_stride))[last_ccs_col];
        }
        else if ( has_even_rows && y == rows / 2 ) {
          a1 = ((const float *)(ccs1_base + (rows - 1) * ccs1_stride))[last_ccs_col];
          a2 = ((const float *)(ccs2_base + (rows - 1) * ccs2_stride))[last_ccs_col];
        }
        else if ( y < half_rows ) {
          a1 = ((const float *)(ccs1_base + (2 * y - 1) * ccs1_stride))[last_ccs_col];
          b1 = ((const float *)(ccs1_base + (2 * y) * ccs1_stride))[last_ccs_col];
          a2 = ((const float *)(ccs2_base + (2 * y - 1) * ccs2_stride))[last_ccs_col];
          b2 = ((const float *)(ccs2_base + (2 * y) * ccs2_stride))[last_ccs_col];
        }
        else {
          const int sym_y = rows - y;
          a1 = ((const float *)(ccs1_base + (2 * sym_y - 1) * ccs1_stride))[last_ccs_col];
          b1 = -((const float *)(ccs1_base + (2 * sym_y) * ccs1_stride))[last_ccs_col];
          a2 = ((const float *)(ccs2_base + (2 * sym_y - 1) * ccs2_stride))[last_ccs_col];
          b2 = -((const float *)(ccs2_base + (2 * sym_y) * ccs2_stride))[last_ccs_col];
        }

        const float mag2 = (a1 * a1 + b1 * b1) * (a2 * a2 + b2 * b2);
        outp[dst_x] = (mag2 > safe_min) ? ((a1 * a2 + b1 * b2) / std::sqrt(mag2)) : 0.0f;
      }
    }
  });

  assignOutOfPlace(_dst, dst);
  return true;
}

/**
 * @brief Radial Fourier Shell/Ring Correlation (FSC) profile for packed OpenCV CCS spectra:
 *        FSC(r) = sum_r Re(S1 * conj(S2)) / sqrt(sum_r |S1|^2 * sum_r |S2|^2)
 *        Dimensionless radius: 0.0 at DC, 1.0 at frame edges, sqrt(2) at corners.
 */
bool fftRadialFSCCCS(const cv::Mat1f & ccsSpectrum1, const cv::Mat1f & ccsSpectrum2,
    cv::Mat1f & outputProfile)
{
  INSTRUMENT_REGION("");

  if ( ccsSpectrum1.empty() || ccsSpectrum2.empty() ) {
    return false;
  }

  if ( ccsSpectrum1.size() != ccsSpectrum2.size() ) {
    CF_ERROR("Sizes of input spectrums %dx%d and %dx%d do not match",
        ccsSpectrum1.cols, ccsSpectrum1.rows,
        ccsSpectrum2.cols, ccsSpectrum2.rows);
    return false;
  }

  const int rows = ccsSpectrum1.rows;
  const int cols = ccsSpectrum1.cols;
  const int cx = cols / 2, cy = rows / 2;
  const int Rmax = (int)(std::sqrt(cx * cx + cy * cy));
  const int numBins = Rmax + 1;
  const float scaleX = float(Rmax * M_SQRT1_2 / cx);
  const float scaleY = float(Rmax * M_SQRT1_2 / cy);

  std::vector<double> globalCross(numBins, 0.0);
  std::vector<double> globalPow1(numBins, 0.0);
  std::vector<double> globalPow2(numBins, 0.0);
  std::mutex mtx;

  const bool is_even_x = (cols % 2 == 0);
  const bool is_even_y = (rows % 2 == 0);

  const uint8_t * spec1_base = ccsSpectrum1.ptr();
  const size_t spec1_stride = ccsSpectrum1.step;
  const uint8_t * spec2_base = ccsSpectrum2.ptr();
  const size_t spec2_stride = ccsSpectrum2.step;

  parallel_for(0, rows, [=, &globalCross, &globalPow1, &globalPow2, &mtx](const auto & range) {

    std::vector<double> localCross(numBins, 0.0);
    std::vector<double> localPow1(numBins, 0.0);
    std::vector<double> localPow2(numBins, 0.0);

    double * __restrict lcrossp = localCross.data();
    double * __restrict lpow1p = localPow1.data();
    double * __restrict lpow2p = localPow2.data();

    for ( int y = rbegin(range); y < rend(range); ++y ) {
      const float * src1p = (const float *)(spec1_base + y * spec1_stride);
      const float * src2p = (const float *)(spec2_base + y * spec2_stride);

      int true_freq_y = 0;
      bool is_pure_real_axis_point = false;
      if ( y == 0 ) {
        true_freq_y = 0;
        is_pure_real_axis_point = true;
      }
      else if ( is_even_y && y == rows - 1 ) {
        true_freq_y = rows / 2;
        is_pure_real_axis_point = true;
      }
      else {
        true_freq_y = ((y & 1) == 0) ? (y / 2) : ((y + 1) / 2);
      }

      // 1. DC (X = 0) Vertical axis
      if ( true ) {
        const float dy = true_freq_y * scaleY;
        const int bin = (int)(dy);
        const double v1 = src1p[0];
        const double v2 = src2p[0];
        const double w = is_pure_real_axis_point ? 1.0 : 2.0;

        lcrossp[bin] += w * (v1 * v2);
        lpow1p[bin] += w * (v1 * v1);
        lpow2p[bin] += w * (v2 * v2);
      }

      // 2. Internal columns (X = 1 ... half_cols - 1)
      if ( true ) {
        const int half_cols = (cols + 1) / 2;
        const float dy = float((y <= rows / 2) ? y : (rows - y)) * scaleY;
        const float dy2 = dy * dy;

        for ( int x = 1; x < half_cols; ++x ) {
          const float dx = x * scaleX;
          const int bin = (int)(std::sqrt(dx * dx + dy2));

          const double a1 = src1p[2 * x - 1];
          const double b1 = src1p[2 * x];
          const double a2 = src2p[2 * x - 1];
          const double b2 = src2p[2 * x];

          lcrossp[bin] += 2.0 * (a1 * a2 + b1 * b2);
          lpow1p[bin] += 2.0 * (a1 * a1 + b1 * b1);
          lpow2p[bin] += 2.0 * (a2 * a2 + b2 * b2);
        }
      }

      // 3. Nyquist column X = N/2
      if ( is_even_x ) {
        const int last_ccs_col = cols - 1;
        const float dx = (cols / 2) * scaleX;
        const float dy = true_freq_y * scaleY;
        const int bin = (int)(std::sqrt(dx * dx + dy * dy));

        const double v1 = src1p[last_ccs_col];
        const double v2 = src2p[last_ccs_col];
        const double w = is_pure_real_axis_point ? 1.0 : 2.0;

        lcrossp[bin] += w * (v1 * v2);
        lpow1p[bin] += w * (v1 * v1);
        lpow2p[bin] += w * (v2 * v2);
      }
    }

    std::lock_guard<std::mutex> lock(mtx);
    for ( int b = 0; b < numBins; ++b ) {
      globalCross[b] += lcrossp[b];
      globalPow1[b] += lpow1p[b];
      globalPow2[b] += lpow2p[b];
    }
  });

  outputProfile.create(1, numBins);
  float * __restrict dstp = outputProfile.ptr<float>(0);
  for ( int i = 0; i < numBins; ++i ) {
    const double denom = std::sqrt(globalPow1[i] * globalPow2[i]);
    dstp[i] = (denom > 0.0) ? float(globalCross[i] / denom) : 0.0f;
  }

  return true;
}

bool fftInverseFilter(cv::InputArray _src, cv::OutputArray _dst, double gain, bool wiener)
{
  if ( _src.empty() ) {
    CF_ERROR("No input filter specified");
    return false;
  }

  if ( _src.depth() != CV_32F ) {
    CF_ERROR("Invalid src pixel depth %d. Only CV_32F is supported", _src.depth());
    return false;
  }

  const float eps = float(1.0 / (gain * gain));
  const float num = 1.0f + eps;

  if ( _src.channels() == 1 ) {
    // Assume real-valued filter

    const cv::Mat1f src = _src.getMat();

    _dst.create(src.size(), src.type());
    cv::Mat1f dst = _dst.getMat();

    const uint8_t * src_base = src.ptr();
    const size_t src_stride = src.step;
    uint8_t * dst_base = dst.ptr();
    const size_t dst_stride = dst.step;

    const int rows = src.rows;
    const int cols = src.cols;

    if ( wiener ) {
      parallel_for(0, rows, [=](const auto & range) {
        for ( int y = rbegin(range); y < rend(range); ++y ) {
          const float * __restrict srcp = (const float *)(src_base + y * src_stride);
          float * __restrict dstp = (float *)(dst_base + y * dst_stride);
          for ( int x = 0; x < cols; ++x ) {
            const float H = srcp[x];
            dstp[x] = H / (H * H + eps);
          }
        }
      });
    }
    else {
      parallel_for(0, rows, [=](const auto & range) {
        for ( int y = rbegin(range); y < rend(range); ++y ) {
          const float * __restrict srcp = (const float *)(src_base + y * src_stride);
          float * __restrict dstp = (float *)(dst_base + y * dst_stride);
          for ( int x = 0; x < cols; ++x ) {
            const float H = srcp[x];
            dstp[x] = std::sqrt(num / (H * H + eps));
          }
        }
      });
    }
  }
  else if (_src.channels() == 2 ){
    // Assume complex-valued filter

    const cv::Mat2f src = _src.getMat();

    _dst.create(src.size(), src.type());
    cv::Mat2f dst = _dst.getMat();

    const uint8_t * src_base = src.ptr();
    const size_t src_stride = src.step;
    uint8_t * dst_base = dst.ptr();
    const size_t dst_stride = dst.step;

    const int rows = src.rows;
    const int cols = src.cols;

    if ( wiener ) {
      parallel_for(0, rows, [=](const auto & range) {
        for ( int y = rbegin(range); y < rend(range); ++y ) {
          const float * __restrict srcp = (const float *)(src_base + y * src_stride);
          float * __restrict dstp = (float *)(dst_base + y * dst_stride);
          for ( int x = 0; x < cols; ++x ) {
            const float re = srcp[2 * x];
            const float im = srcp[2 * x + 1];
            const float inv_denom = 1.0f / (re * re + im * im + eps);
            dstp[2 * x] = re * inv_denom;
            dstp[2 * x + 1] = -im * inv_denom;
          }
        }
      });
    }
    else {
      parallel_for(0, rows, [=](const auto & range) {
        for ( int y = rbegin(range); y < rend(range); ++y ) {
          const float * __restrict srcp = (const float *)(src_base + y * src_stride);
          float * __restrict dstp = (float *)(dst_base + y * dst_stride);
          for ( int x = 0; x < cols; ++x ) {
            const float re = srcp[2 * x];
            const float im = srcp[2 * x + 1];
            const float h2 = re * re + im * im;
            const float scale = std::sqrt(num / (h2 * (h2 + eps)));
            dstp[2 * x] = re * scale;
            dstp[2 * x + 1] = -im * scale;
          }
        }
      });
    }
  }
  else {
    CF_ERROR("Invalid number of src channels: %d. Must be 1 or 2", _src.channels());
    return false;
  }

  return true;
}

