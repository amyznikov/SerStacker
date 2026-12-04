/*
 * c_cfa_drizzle.cc
 *
 *  Created on: Nov 28, 2026
 *      Author: amyznikov
 */
#include "c_frame_accumulation.h"
#include "cfa_drizzle.h"
#include <core/proc/pixtype.h>
#include <core/proc/run-loop.h>
#include <core/ssprintf.h>
#include <core/debug.h>

#ifndef ALWAYS_INLINE
#if defined(_MSC_VER)
#  define ALWAYS_INLINE __forceinline
#elif defined(__GNUC__) || defined(__clang__)
#  define ALWAYS_INLINE inline __attribute__((always_inline))
#else
#  define ALWAYS_INLINE inline
#endif
#endif // ALWAYS_INLINE

void c_cfa_drizzle::generate_cfa_lut()
{
  switch (_colorid) {
    case COLORID_BAYER_RGGB:
      /*
       * R G
       * G B
       * */
      _cfa_lut[0][0] = BAYER_R; _cfa_lut[0][1] = BAYER_G;
      _cfa_lut[1][0] = BAYER_G; _cfa_lut[1][1] = BAYER_B;
      break;

    case COLORID_BAYER_GRBG:
      /*
       * G R
       * B G
       * */
      _cfa_lut[0][0] = BAYER_G; _cfa_lut[0][1] = BAYER_R;
      _cfa_lut[1][0] = BAYER_B; _cfa_lut[1][1] = BAYER_G;
      break;

    case COLORID_BAYER_GBRG:
      /*
       * G B
       * R G
       * */
      _cfa_lut[0][0] = BAYER_G; _cfa_lut[0][1] = BAYER_B;
      _cfa_lut[1][0] = BAYER_R; _cfa_lut[1][1] = BAYER_G;
      break;

    case COLORID_BAYER_BGGR:
      /*
       * B G
       * G R
       * */
      _cfa_lut[0][0] = BAYER_B; _cfa_lut[0][1] = BAYER_G;
      _cfa_lut[1][0] = BAYER_G; _cfa_lut[1][1] = BAYER_R;
      break;

    default:
      break;
  }
}

bool c_cfa_drizzle::add(cv::InputArray src, cv::InputArray weights)
{
  const cv::Size src_size = src.size();
  const int src_channels = src.channels();
  const int msk_channels = weights.empty() ? 1 : weights.channels();

  if ( src.empty() || src.channels() != 1 ) {
    CF_ERROR("Expected non-empty single-channel raw bayer image, got channels=%d", src.channels());
    return false;
  }

  cv::Size dst_size;
  double accScale = 1.0;

  switch (_scale) {
    case DRIZZLE_SCALE_10x:
      dst_size = src_size;
      break;
    case DRIZZLE_SCALE_15x:
      dst_size.width = src_size.width * 3 / 2;
      dst_size.height = src_size.height * 3 / 2;
      accScale = 1.5;
      break;
    case DRIZZLE_SCALE_20x:
      dst_size.width = src_size.width * 2;
      dst_size.height = src_size.height * 2;
      accScale = 2;
      break;
    case DRIZZLE_SCALE_30x:
      dst_size.width = src_size.width * 3;
      dst_size.height = src_size.height * 3;
      accScale = 3;
      break;
    case DRIZZLE_SCALE_40x:
      dst_size.width = src_size.width * 4;
      dst_size.height = src_size.height * 4;
      accScale = 4;
      break;

    default:
      CF_ERROR("Bad or not supported scale = %d requested", _scale);
      return false;
  }

  if ( true ) {
    std::scoped_lock lock(_mtx);

    if ( _accumulated_frames < 1 ) {
      _accumulator.create(dst_size);
      _counter.create(dst_size);
      _accumulator.setTo(cv::Scalar::all(0));
      _counter.setTo(cv::Scalar::all(0));
      _accumulated_frames = 0;
      generate_cfa_lut();
    }
    else if ( _accumulator.size() != dst_size ) {
      CF_ERROR("Expected destination size (%dx%d) does not match accumulator size (%dx%d)",
          dst_size.width, dst_size.height, _accumulator.cols, _accumulator.rows);
      return false;
    }
  }

  if( !cfa_drizzle_accumulate(src, weights, _accumulator, _counter, _rmap, _cfa_lut, 1.0 / accScale, accScale) ) {
    CF_ERROR("cfa_accumulate() fails");
    return false;
  }

  ++_accumulated_frames;
  return true;
}


bool c_cfa_drizzle::compute(cv::OutputArray avg, cv::OutputArray mask, double dscale, int ddepth) const
{
  if ( !avg.needed() && !mask.needed() ) {
    return true;
  }

  cv::Mat3f acc, cntr;
  int accumulated_frames = 0;

  synchronized([&]() {
    acc = _accumulator;
    cntr = _counter;
    accumulated_frames = _accumulated_frames;
  });

  if ( accumulated_frames < 1 ) {
    CF_ERROR("no frames");
    return false;
  }

  if ( !cfa_drizzle_compute(acc, cntr, avg, mask, dscale, ddepth) ) {
    CF_ERROR("cfa_drizzle_compute() fails");
    return false;
  }

  return true;
}


