/*
 * scaled_remap.cc
 *
 *  Created on: Dec 15, 2026
 *      Author: amyznikov
 */
#include "scaled_remap.h"
#include <core/proc/upscale_remap.h>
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
#endif

#ifndef CV_LIKELY
#if defined(__GNUC__) || defined(__clang__)
#  define CV_LIKELY(x) __builtin_expect(!!(x), 1)
#else
#  define CV_LIKELY(x) (x)
#endif
#endif // CV_LIKELY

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

namespace {

// Construct final valid_rmap of size roi.size() from an already-scaled ref_valid_rmap
// or from a scaled regular grid within the roi, if ref_valid_rmap is empty.
static void add_cuv_to_rmap(const cv::Mat2f & reference_rmap, const cv::Mat2f & cuv,
    const cv::Size & srcSize,
    DRIZZLE_SCALE scale,
    const cv::Rect & roi,
    cv::Mat2f & out_channel_rmap)
{
  INSTRUMENT_REGION("");

  const uint8_t * const cuv_base = cuv.ptr();
  const size_t cuv_stride = cuv.step;
  const int sxmax = srcSize.width - 1;
  const int symax = srcSize.height - 1;

  out_channel_rmap.create(roi.size());
  uint8_t * const dst_base = out_channel_rmap.ptr();
  const size_t dst_stride = out_channel_rmap.step;

  if( reference_rmap.empty() ) {
    // empty rmap: compute (u, v) in the src space for the pixels in the ROI
    const float inv_scale = float(1.0 / get_acc_scale(scale));
    const float offset = 0.5f * inv_scale - 0.5f;
    const int roi_x0 = roi.x;
    const int roi_y0 = roi.y;
    const int w = roi.width;
    const int h = roi.height;

    parallel_for(0, h, [=](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        const float py = (y + roi_y0) * inv_scale + offset;
        const int sy = std::clamp(int(py + 0.5f), 0, symax);
        const cv::Vec2f * const __restrict cuvp = (const cv::Vec2f *)(cuv_base + sy * cuv_stride);
        cv::Vec2f * const __restrict dstp = (cv::Vec2f *)(dst_base + y * dst_stride);

        for ( int x = 0; x < w; ++x ) {
          const float px = (x + roi_x0) * inv_scale + offset;
          const int sx = std::clamp(int(px + 0.5f), 0, sxmax);
          dstp[x] = cv::Vec2f(px, py) + cuvp[sx];
        }
      }
    });
  }
  else {
    const uint8_t * const rmap_base = reference_rmap.ptr();
    const size_t rmap_stride = reference_rmap.step;
    const int w = roi.width;
    const int h = roi.height;

    parallel_for(0, h, [=](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        const cv::Vec2f * const __restrict rp = (const cv::Vec2f *)(rmap_base + y * rmap_stride);
        cv::Vec2f * const __restrict dstp = (cv::Vec2f *)(dst_base + y * dst_stride);
        for ( int x = 0; x < w; ++x ) {
          const cv::Vec2f p = rp[x];
          if ( p[0] < 0.f || p[1] < 0.f ) {
            dstp[x] = p;
          }
          else {
            const int sx = std::clamp(int(p[0] + 0.5f), 0, sxmax);
            const int sy = std::clamp(int(p[1] + 0.5f), 0, symax);
            const cv::Vec2f * const __restrict cuvp = (const cv::Vec2f *)(cuv_base + sy * cuv_stride);
            dstp[x] = p + cuvp[sx];
          }
        }
      }
    });
  }
}

static void remap_weights(cv::InputArray weights,
    const cv::Size & srcSize,
    const cv::Mat2f & valid_rmap, // empty if rmap was empty
    DRIZZLE_SCALE scale,
    const cv::Size & scaledGridSize,
    const cv::Rect & roi,
    cv::OutputArray remapped_weights)
{
  INSTRUMENT_REGION("");

  if( valid_rmap.empty() ) {
    if( weights.empty() ) {
      remapped_weights.release();
    }
    else if( scale == DRIZZLE_SCALE_10x ) {
      weights.getMat()(roi).copyTo(remapped_weights);
    }
    else {
      cv::Mat resized;
      const int w_interp = (weights.depth() == CV_8U) ? cv::INTER_NEAREST : cv::INTER_LINEAR;
      cv::resize(weights, resized, scaledGridSize, 0, 0, w_interp);
      remapped_weights.assign(resized(roi));
    }
  }
  else {
    if( weights.empty() ) {
      cv::remap(cv::Mat1b(srcSize, 255), remapped_weights, valid_rmap, cv::noArray(),
          cv::INTER_NEAREST, cv::BORDER_CONSTANT);
    }
    else if( weights.depth() == CV_8U ) {
      cv::remap(weights, remapped_weights, valid_rmap, cv::noArray(),
          cv::INTER_NEAREST, cv::BORDER_CONSTANT);
    }
    else {
      cv::remap(weights, remapped_weights, valid_rmap, cv::noArray(),
          cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    }
  }
}

} // namespace

//bool scaled_remap(cv::InputArray src, cv::InputArray weights,
//    cv::InputArray rmap,
//    DRIZZLE_SCALE scale,
//    int interpolation,
//    const cv::Rect & validROI,
//    cv::OutputArray remapped_src,
//    cv::OutputArray remapped_weights)
//{
//  INSTRUMENT_REGION("");
//
//  if( src.empty() ) {
//    CF_ERROR("scaled_remap: input src is empty");
//    return false;
//  }
//
//  const cv::Size srcSize = src.size();
//  const cv::Size gridSize = rmap.empty() ? srcSize : rmap.size();
//  const cv::Size scaledGridSize = scale_size(gridSize, scale);
//
//  const cv::Rect roi = validROI.empty() ?
//      cv::Rect(0, 0, scaledGridSize.width, scaledGridSize.height) :
//      (validROI & cv::Rect(0, 0, scaledGridSize.width, scaledGridSize.height));
//
//  if( roi.empty() ) {
//    CF_ERROR("scaled_remap: empty valid ROI");
//    return false;
//  }
//
//  if( rmap.empty() ) {
//    if( remapped_src.needed() ) {
//      if( scale == DRIZZLE_SCALE_10x ) {
//        src.getMat()(roi).copyTo(remapped_src);
//      }
//      else {
//        cv::Mat resized_src;
//        cv::resize(src, resized_src, scaledGridSize, 0, 0, interpolation);
//        remapped_src.assign(resized_src(roi));
//      }
//    }
//
//    if( remapped_weights.needed() ) {
//      remap_weights(weights, srcSize, cv::Mat2f(), scale, scaledGridSize, roi,
//          remapped_weights);
//    }
//  }
//  else {
//    if( rmap.type() != CV_32FC2 ) {
//      CF_ERROR("scaled_remap: bad rmap type=%d, expected CV_32FC2", rmap.type());
//      return false;
//    }
//
//    cv::Mat2f current_rmap, scaled_rmap;
//    if( scale == DRIZZLE_SCALE_10x ) {
//      current_rmap = rmap.getMat();
//    }
//    else {
//      if( !upscaleRemap(rmap, scaled_rmap, scaledGridSize) ) {
//        CF_ERROR("scaled_remap: upscaleRemap() fails");
//        return false;
//      }
//      current_rmap = scaled_rmap;
//    }
//
//    const cv::Mat2f valid_rmap = current_rmap(roi);
//
//    if( remapped_src.needed() ) {
//      cv::remap(src, remapped_src, valid_rmap, cv::noArray(),
//          interpolation, cv::BORDER_REFLECT101);
//    }
//
//    if( remapped_weights.needed() ) {
//      remap_weights(weights, srcSize, valid_rmap, scale, scaledGridSize, roi,
//          remapped_weights);
//    }
//  }
//
//  return true;
//}
// V5
bool scaled_remap(cv::InputArray src, cv::InputArray weights,
    cv::InputArray rmap,
    DRIZZLE_SCALE scale,
    int interpolation,
    const cv::Rect & validROI,
    cv::OutputArray remapped_src,
    cv::OutputArray remapped_weights,
    const cv::Mat2f cuv[/*src.channels()*/])
{
  INSTRUMENT_REGION("");

  if( src.empty() ) {
    CF_ERROR("scaled_remap: input src is empty");
    return false;
  }

  if( !rmap.empty() && rmap.type() != CV_32FC2 ) {
    CF_ERROR("scaled_remap: bad rmap type=%d, expected CV_32FC2", rmap.type());
    return false;
  }

  const int cn = src.channels();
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

  bool have_cuv = false;
  if( cuv ) {
    for( int c = 0; c < cn; ++c ) {
      if( !cuv[c].empty() ) {
        have_cuv = true;
        if( cuv[c].size() != srcSize ) {
          CF_ERROR("cuv[c=%d] size %dx%d must match src size %dx%d", c,
              cuv[c].cols, cuv[c].rows, srcSize.width, srcSize.height);
          return false;
        }
      }
    }
  }

  cv::Mat2f reference_rmap;

  if( !have_cuv ) {
    if( rmap.empty() ) {
      if( remapped_src.needed() ) {
        if( scale == DRIZZLE_SCALE_10x ) {
          src.getMat()(roi).copyTo(remapped_src);
        }
        else {
          cv::Mat resized;
          cv::resize(src, resized, scaledGridSize, 0, 0, interpolation);
          remapped_src.assign(resized(roi));
        }
      }
    }
    else {
      cv::Mat2f current_rmap;

      if( scale == DRIZZLE_SCALE_10x ) {
        current_rmap = rmap.getMat();
      }
      else if( !upscaleRemap(rmap, current_rmap, scaledGridSize) ) {
        CF_ERROR("scaled_remap: upscaleRemap() fails");
        return false;
      }

      reference_rmap = current_rmap(roi);

      if( remapped_src.needed() ) {
        cv::remap(src, remapped_src, reference_rmap, cv::noArray(),
            interpolation, cv::BORDER_REFLECT101);
      }
    }
  }
  else {
    // The reference map is scaled once and immediately cropped by roi
    if( !rmap.empty() ) {
      if( scale == DRIZZLE_SCALE_10x ) {
        reference_rmap = rmap.getMat()(roi);
      }
      else if( !upscaleRemap(rmap, reference_rmap, scaledGridSize) ) {
        CF_ERROR("scaled_remap: upscaleRemap() fails for reference rmap");
        return false;
      }
      else {
        reference_rmap = reference_rmap(roi);
      }
    }

    // Per-channel remap reusing a single ch_valid_rmap buffer
    if ( remapped_src.needed() ) {
      // First remap the entire src into remapped_src using ref_valid_rmap:
      // reference channels (where cuv[c].empty() is true) end up in their correct positions immediately, without needing extractChannel or merge!

      if ( !reference_rmap.empty() ) {
        cv::remap(src, remapped_src, reference_rmap, cv::noArray(),
            interpolation, cv::BORDER_REFLECT101);
      }
      else if ( scale == DRIZZLE_SCALE_10x ) {
        src.getMat()(roi).copyTo(remapped_src);
      }
      else {
        cv::Mat resized;
        cv::resize(src, resized, scaledGridSize, 0, 0, interpolation);
        remapped_src.assign(resized(roi));
      }

      // Overwrite only channels for which cuv[c] is specified
      cv::Mat current_src_channel, remapped_channel;
      cv::Mat2f current_channel_rmap;
      cv::Mat & dstm = remapped_src.getMatRef();

      for ( int c = 0; c < cn; ++c ) {
        if ( !cuv[c].empty() ) {
          cv::extractChannel(src, current_src_channel, c);
          add_cuv_to_rmap(reference_rmap, cuv[c], srcSize, scale, roi, current_channel_rmap);
          cv::remap(current_src_channel, remapped_channel, current_channel_rmap, cv::noArray(),
              interpolation, cv::BORDER_REFLECT101);
          cv::insertChannel(remapped_channel, dstm, c);
        }
      }
    }
  }

  // remap weights always on reference_rmap
  if( remapped_weights.needed() ) {
    remap_weights(weights, srcSize, reference_rmap, scale, scaledGridSize, roi,
        remapped_weights);
  }

  return true;
}
