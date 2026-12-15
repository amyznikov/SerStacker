/*
 * c_weigthed_average.cc
 *
 *  Created on: Nov 28, 2026
 *      Author: amyznikov
 */
//#include "c_frame_accumulation.h"
#include "c_weigthed_average.h"
#include "weighted_average.h"
#include <core/proc/pixtype.h>
#include <core/proc/run-loop.h>
#include <core/debug.h>

void c_weigthed_average::clear()
{
  _acc.release();
  _cntr.release();
  _accumulated_frames = 0;
}

bool c_weigthed_average::add(cv::InputArray src, cv::InputArray weights)
{
  INSTRUMENT_REGION("");

  if ( _accumulated_frames < 1 ) {
    const int wcn = (!weights.empty() && weights.channels() == src.channels()) ? src.channels() : 1;
    _acc.create(src.size(), CV_MAKETYPE(CV_32F, src.channels()));
    _cntr.create(src.size(), CV_MAKETYPE(CV_32F, wcn));
    _acc.setTo(0);
    _cntr.setTo(0);
    _accumulated_frames = 0;
  }

  if ( src.size() != _acc.size() ) {
    CF_ERROR("ERROR in weigthed_frame_average: current frame (%dx%d) and accumulator (%dx%d) sizes not match",
        src.cols(), src.rows(), _acc.cols, _acc.rows );
    return false;
  }

  if ( src.channels() != _acc.channels() ) {
    CF_ERROR("ERROR in weigthed_frame_average: current frame (%d) and accumulator (%d) channel count not match",
        src.channels(), _acc.channels());
    return false;
  }

  if( !weights.empty() && src.size() != weights.size() ) {
    CF_ERROR("ERROR in weigthed_frame_average: image size=%dx%d and weights size = %dx%d not match",
        src.cols(), src.rows(),
        weights.cols(), weights.rows());
    return false;
  }

  if ( !weighted_average_update(src, weights, _acc, _cntr) ) {
    CF_ERROR("weighted_average_update() fails");
    return false;
  }

  ++_accumulated_frames;

  return true;
}

bool c_weigthed_average::compute(cv::OutputArray avg, cv::OutputArray mask, double dscale, int ddepth) const
{
  INSTRUMENT_REGION("");

  cv::Mat acc, cntr;
  int accumulated_frames = 0;

  synchronized([&]() {
    acc = _acc;
    cntr = _cntr;
    accumulated_frames = _accumulated_frames;
  });

  if( accumulated_frames < 1 ) {
    CF_ERROR("no frames");
    return false;
  }

  return weighted_average_compute(acc, cntr, avg, mask, dscale, ddepth);
}



