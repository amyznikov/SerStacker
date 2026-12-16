/*
 * scaled_remap.cc
 *
 *  Created on: Dec 15, 2026
 *      Author: amyznikov
 */
#include "scaled_remap.h"
#include <core/proc/upscale_remap.h>
#include <core/ssprintf.h>
#include <core/debug.h>

template<>
const c_enum_member* members_of<DRIZZLE_SCALE>()
{
  static const c_enum_member members[] = {
      { DRIZZLE_SCALE_10x, "SCALE_x1.0", "" },
      { DRIZZLE_SCALE_15x, "SCALE_x1.5", "" },
      { DRIZZLE_SCALE_20x, "SCALE_x2.0", "" },
      { DRIZZLE_SCALE_30x, "SCALE_x3.0", "" },
      { DRIZZLE_SCALE_40x, "SCALE_x4.0", "" },
      { DRIZZLE_SCALE_10x } // default, must be last
  };
  return members;
}

bool scaled_remap(cv::InputArray src, cv::InputArray weights,
    cv::InputArray rmap,
    DRIZZLE_SCALE scale,
    int interpolation,
    const cv::Rect & validROI,
    cv::OutputArray remapped_src,
    cv::OutputArray remapped_weights,
    cv::Mat2f & scratch_rmap)
{
  if( src.empty() ) {
    CF_ERROR("scaled_remap: input src is empty");
    return false;
  }

  const cv::Size srcSize = src.size();
  const cv::Size gridSize = rmap.empty() ? srcSize : rmap.size();
  const cv::Size scaledGridSize = scale_size(gridSize, scale);

  const cv::Rect roi = validROI.empty() ?
      cv::Rect(0, 0, scaledGridSize.width, scaledGridSize.height) :
      (validROI & cv::Rect(0, 0, scaledGridSize.width, scaledGridSize.height));

  if( roi.empty() ) {
    CF_ERROR("scaled_remap: empty valid ROI");
    return false;
  }

  if( rmap.empty() ) {
    // No remap given
    if( scale == DRIZZLE_SCALE_10x ) {
      if( remapped_src.needed() ) {
        src.getMat()(roi).copyTo(remapped_src);
      }
      if( remapped_weights.needed() ) {
        if( !weights.empty() ) {
          weights.getMat()(roi).copyTo(remapped_weights);
        }
        else {
          remapped_weights.release();
        }
      }
    }
    else {
      if( remapped_src.needed() ) {
        cv::Mat resized_src;
        cv::resize(src, resized_src, scaledGridSize, 0, 0, interpolation);
        resized_src(roi).copyTo(remapped_src);
      }
      if( remapped_weights.needed() ) {
        if( !weights.empty() ) {
          cv::Mat resized_weights;
          const int w_interp = (weights.depth() == CV_8U) ? cv::INTER_NEAREST : cv::INTER_LINEAR;
          cv::resize(weights, resized_weights, scaledGridSize, 0, 0, w_interp);
          resized_weights(roi).copyTo(remapped_weights);
        }
        else {
          remapped_weights.release();
        }
      }
    }
  }
  else {
    // rmap is given (CV_32FC2)
    if( rmap.type() != CV_32FC2 ) {
      CF_ERROR("scaled_remap: bad rmap type=%d, expected CV_32FC2", rmap.type());
      return false;
    }

    cv::Mat2f current_remap;
    if( scale == DRIZZLE_SCALE_10x ) {
      current_remap = rmap.getMat();
    }
    else {
      if( !upscaleRemap(rmap, scratch_rmap, scaledGridSize) ) {
        CF_ERROR("scaled_remap: upscaleRemap() fails");
        return false;
      }
      current_remap = scratch_rmap;
    }

    const cv::Mat2f valid_remap = current_remap(roi);

    if( remapped_src.needed() ) {
      cv::remap(src, remapped_src, valid_remap, cv::noArray(),
          interpolation, cv::BORDER_REFLECT101);
    }

    if( remapped_weights.needed() ) {
      if( weights.empty() ) {
        cv::remap(cv::Mat1b(srcSize, 255), remapped_weights, valid_remap, cv::noArray(),
            cv::INTER_NEAREST, cv::BORDER_CONSTANT);
      }
      else if( weights.depth() == CV_8U ) {
        cv::remap(weights, remapped_weights, valid_remap, cv::noArray(),
            cv::INTER_NEAREST, cv::BORDER_CONSTANT);
      }
      else {
        cv::remap(weights, remapped_weights, valid_remap, cv::noArray(),
            cv::INTER_LINEAR, cv::BORDER_CONSTANT);
      }
    }
  }

  return true;
}

