/*
 * c_rgb_drizzle.cc
 *
 *  Created on: Nov 28, 2026
 *      Author: amyznikov
 */
#include "c_frame_accumulation.h"
#include "rgb_drizzle.h"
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


bool c_rgb_drizzle::add(cv::InputArray src, cv::InputArray mask)
{
  const cv::Size src_size = src.size();
  const int src_channels = src.channels();
  const int msk_channels = mask.empty() ? 1 : mask.channels();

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

    if( _accumulated_frames < 1 ) {
      _accumulator.create(dst_size, CV_MAKETYPE(CV_32F, src_channels));
      _counter.create(dst_size, CV_MAKETYPE(CV_32F, msk_channels));
      _accumulator.setTo(cv::Scalar::all(0));
      _counter.setTo(cv::Scalar::all(0));
      _accumulated_frames = 0;
    }
    else if( _accumulator.size() != dst_size ) {
      CF_ERROR("Expected destination size (%dx%d) does not match accumulator size (%dx%d)",
          dst_size.width, dst_size.height, _accumulator.cols, _accumulator.rows);
      return false;
    }
  }

  if( !rgb_drizzle_accumulate(src, mask, _accumulator, _counter, _rmap, accScale, 1.0 / accScale) ) {
    CF_ERROR("cfa_accumulate() fails");
    return false;
  }

  if ( true ) {
    double minv = 0, maxv = 0;
    cv::minMaxLoc(_counter, &minv, &maxv);
    CF_DEBUG("_counter: minv=%g maxv=%g", minv, maxv);
  }


  ++_accumulated_frames;
  return true;
}

bool c_rgb_drizzle::compute(cv::OutputArray avg, cv::OutputArray mask, double dscale, int ddepth) const
{
  if ( !avg.needed() && !mask.needed() ) {
    return true;
  }

  cv::Mat acc, cntr;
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

  if ( !rgb_drizzle_compute(acc, cntr, avg, mask, dscale, ddepth) ) {
    CF_ERROR("rgb_drizzle_compute() fails");
    return false;
  }

  return true;
}





