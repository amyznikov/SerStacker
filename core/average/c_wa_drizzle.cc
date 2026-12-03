/*
 * c_wa_drizzle.cc
 *
 *  Created on: Dec 3, 2026
 *      Author: amyznikov
 */
#include "c_frame_accumulation.h"
#include "weighted_average.h"
#include <core/proc/upscale_remap.h>
#include <core/proc/area_remap.h>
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



bool c_wa_drizzle::add(cv::InputArray src, cv::InputArray mask)
{
  const int src_channels = src.channels();
  const int msk_channels = mask.empty() ? 1 : mask.channels();

  const cv::Size srcSize = src.size();
  cv::Size dstSize;

  switch (_scale) {
    case DRIZZLE_SCALE_10x:
      dstSize = srcSize;
      break;
    case DRIZZLE_SCALE_15x:
      dstSize.width = srcSize.width * 3 / 2;
      dstSize.height = srcSize.height * 3 / 2;
      break;
    case DRIZZLE_SCALE_20x:
      dstSize.width = srcSize.width * 2;
      dstSize.height = srcSize.height * 2;
      break;
    case DRIZZLE_SCALE_30x:
      dstSize.width = srcSize.width * 3;
      dstSize.height = srcSize.height * 3;
      break;
    case DRIZZLE_SCALE_40x:
      dstSize.width = srcSize.width * 4;
      dstSize.height = srcSize.height * 4;
      break;

    default:
      CF_ERROR("Bad or not supported scale = %d requested", _scale);
      return false;
  }

  if ( true ) {
    std::scoped_lock lock(_mtx);

    if( _accumulated_frames < 1 ) {
      _accumulator.create(dstSize, CV_MAKETYPE(CV_32F, src_channels));
      _counter.create(dstSize, CV_MAKETYPE(CV_32F, msk_channels));
      _accumulator.setTo(cv::Scalar::all(0));
      _counter.setTo(cv::Scalar::all(0));
      _accumulated_frames = 0;
    }
    else if( _accumulator.size() != dstSize ) {
      CF_ERROR("Expected destination size (%dx%d) does not match accumulator size (%dx%d)",
          dstSize.width, dstSize.height, _accumulator.cols, _accumulator.rows);
      return false;
    }
  }


  cv::Mat remapped_src, remapped_weights;
  if ( _rmap.empty() ) {
    remapped_src = src.getMat();
    if ( !mask.empty() ) {
      remapped_weights = mask.getMat();
    }
  }
  else {

#if 1
    cv::Mat current_remap;
    if ( _scale == DRIZZLE_SCALE_10x ) {
      current_remap = _rmap;
    }
    else {
      upscaleRemap(_rmap, _scaled_rmap, dstSize);
      current_remap = _scaled_rmap;
    }
    if( !areaRemap(src, mask, current_remap, remapped_src, remapped_weights, -1, 0.5f) ) {
      CF_ERROR("areaRemap() fails");
      return false;
    }
#else
    cv::Mat current_remap;
    if ( _scale == DRIZZLE_SCALE_10x ) {
      current_remap = _rmap;
    }
    else {
      upscaleRemap(_rmap, _scaled_rmap, dstSize);
      current_remap = _scaled_rmap;
    }
    cv::remap(src, remapped_src, current_remap, cv::noArray(), cv::INTER_CUBIC, cv::BORDER_REFLECT101);
    if ( !mask.empty() ) {
      const int interpolation = (mask.depth() == CV_8U) ? cv::INTER_NEAREST : cv::INTER_LINEAR;
      cv::remap(mask, remapped_weights, current_remap, cv::noArray(), interpolation, cv::BORDER_CONSTANT);
    }
#endif
  }

  if ( !weighted_average_update(remapped_src, remapped_weights, _accumulator, _counter) ) {
    CF_ERROR("weighted_average_update() fails");
    return false;
  }

  ++_accumulated_frames;
  return true;
}

bool c_wa_drizzle::compute(cv::OutputArray avg, cv::OutputArray mask, double dscale, int ddepth) const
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

  if ( !weighted_average_compute(acc, cntr, avg, mask, dscale, ddepth) ) {
    CF_ERROR("weighted_average_compute() fails");
    return false;
  }

  return true;
}

