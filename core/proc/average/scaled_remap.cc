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

static ALWAYS_INLINE
cv::Vec2f sample_uv_bilinear(const cv::Mat2f & uv, float u, float v)
{
  const int uv_cols = uv.cols;
  const int uv_rows = uv.rows;
  const uint8_t * const __restrict uv_base = uv.ptr();
  const size_t uv_stride = uv.step;

  const int ux0 = cvFloor(u);
  const int uy0 = cvFloor(v);
  const float fx = u - float(ux0);
  const float fy = v - float(uy0);

  if ( CV_LIKELY(unsigned(ux0) < unsigned(uv_cols - 1) && unsigned(uy0) < unsigned(uv_rows - 1)) ) {
    const cv::Vec2f * const __restrict r0 = (const cv::Vec2f *)(uv_base + size_t(uy0) * uv_stride) + ux0;
    const cv::Vec2f * const __restrict r1 = (const cv::Vec2f *)(uv_base + size_t(uy0 + 1) * uv_stride) + ux0;
    const float t0x = r0[0][0] + (r0[1][0] - r0[0][0]) * fx;
    const float t0y = r0[0][1] + (r0[1][1] - r0[0][1]) * fx;
    const float t1x = r1[0][0] + (r1[1][0] - r1[0][0]) * fx;
    const float t1y = r1[0][1] + (r1[1][1] - r1[0][1]) * fx;
    return cv::Vec2f(u + t0x + (t1x - t0x) * fy, v + t0y + (t1y - t0y) * fy);
  }

  const int max_ux = uv_cols - 1;
  const int max_uy = uv_rows - 1;
  const int ix0 = std::clamp(ux0, 0, max_ux);
  const int ix1 = std::clamp(ux0 + 1, 0, max_ux);
  const int iy0 = std::clamp(uy0, 0, max_uy);
  const int iy1 = std::clamp(uy0 + 1, 0, max_uy);

  const cv::Vec2f * const __restrict r0 = (const cv::Vec2f *)(uv_base + size_t(iy0) * uv_stride);
  const cv::Vec2f * const __restrict r1 = (const cv::Vec2f *)(uv_base + size_t(iy1) * uv_stride);

  const float t0x = r0[ix0][0] + (r0[ix1][0] - r0[ix0][0]) * fx;
  const float t0y = r0[ix0][1] + (r0[ix1][1] - r0[ix0][1]) * fx;
  const float t1x = r1[ix0][0] + (r1[ix1][0] - r1[ix0][0]) * fx;
  const float t1y = r1[ix0][1] + (r1[ix1][1] - r1[ix0][1]) * fx;

  return cv::Vec2f(u + t0x + (t1x - t0x) * fy, v + t0y + (t1y - t0y) * fy);
}

static void build_channel_remap_1x(const cv::Mat2f & rmap, const cv::Mat2f & uv,
    const cv::Size & srcSize,
    const cv::Size & scaledGridSize,
    const cv::Rect & roi,
    cv::Mat2f & out_remap)
{
  out_remap.create(roi.size());
  uint8_t * const dst_base = out_remap.ptr();
  const size_t dst_stride = out_remap.step;

  if ( rmap.empty() ) {
    const float sx = float(srcSize.width) / float(scaledGridSize.width);
    const float sy = float(srcSize.height) / float(scaledGridSize.height);

    parallel_for(0, roi.height, [=](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        cv::Vec2f * const __restrict dstp = (cv::Vec2f * )(dst_base + y * dst_stride);
        const float v = (float(y + roi.y) + 0.5f) * sy - 0.5f;
        for ( int x = 0; x < roi.width; ++x ) {
          const float u = (float(x + roi.x) + 0.5f) * sx - 0.5f;
          dstp[x] = sample_uv_bilinear(uv, u, v);
        }
      }
    });

  }
  else {

    const uint8_t * const rmap_base = rmap.ptr();
    const size_t rmap_stride = rmap.step;

    parallel_for(0, roi.height, [=](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {
        const cv::Vec2f * const __restrict srcp = (const cv::Vec2f * )(rmap_base + (y + roi.y) * rmap_stride) + roi.x;
        cv::Vec2f * const __restrict dstp = (cv::Vec2f * )(dst_base + y * dst_stride);
        for ( int x = 0; x < roi.width; ++x ) {
          dstp[x] = sample_uv_bilinear(uv, srcp[x][0], srcp[x][1]);
        }
      }
    });
  }
}

} // namespace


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

#if 1
bool scaled_remap(cv::InputArray src,
    cv::InputArray weights,
    cv::InputArray _rmap,
    DRIZZLE_SCALE scale,
    int interpolation,
    const cv::Rect & validROI,
    cv::OutputArray remapped_src,
    cv::OutputArray remapped_weights,
    cv::Mat2f & scratch_rmap,
    const cv::Mat2f uv[/*src.channes()*/])
{
  if ( !uv || src.empty() ) {
    return scaled_remap(src, weights, _rmap, scale, interpolation,
        validROI, remapped_src, remapped_weights, scratch_rmap);
  }

  const int cn = src.channels();
  bool has_uv = false;

  for ( int c = 0; c < cn; ++c ) {
    if ( !uv[c].empty() ) {
      if ( uv[c].cols < 1 || uv[c].rows < 1 ) {
        CF_ERROR("scaled_remap: invalid uv[%d] size %dx%d", c, uv[c].cols, uv[c].rows);
        return false;
      }
      has_uv = true;
    }
  }

  if ( !has_uv ) {
    return scaled_remap(src, weights, _rmap, scale, interpolation,
        validROI, remapped_src, remapped_weights, scratch_rmap);
  }

  const cv::Size srcSize = src.size();
  const cv::Size gridSize = _rmap.empty() ? srcSize : _rmap.size();
  const cv::Size scaledGridSize = scale_size(gridSize, scale);

  const cv::Rect roi = validROI.empty() ?
      cv::Rect(0, 0, scaledGridSize.width, scaledGridSize.height) :
      (validROI & cv::Rect(0, 0, scaledGridSize.width, scaledGridSize.height));

  if ( roi.empty() ) {
    CF_ERROR("scaled_remap: empty valid ROI");
    return false;
  }

  if ( !_rmap.empty() && _rmap.type() != CV_32FC2 ) {
    CF_ERROR("scaled_remap: bad rmap type=%d, expected CV_32FC2", _rmap.type());
    return false;
  }

  const cv::Mat2f rmap = _rmap.empty() ? cv::Mat2f() : _rmap.getMat();

  if ( remapped_src.needed() ) {

    remapped_src.create(roi.size(), src.type());
    cv::Mat dst = remapped_src.getMatRef();

    cv::Mat srcc, dstc;

    for ( int c = 0; c < cn; ++c ) {
      cv::extractChannel(src, srcc, c);

      if ( !uv[c].empty() ) {
        if ( rmap.empty() || scale == DRIZZLE_SCALE_10x ) {
          build_channel_remap_1x(rmap, uv[c], srcSize, scaledGridSize, roi, scratch_rmap);
          cv::remap(srcc, dstc, scratch_rmap, cv::noArray(),
              interpolation, cv::BORDER_REFLECT101);
        }
        else {
          if ( !upscaleRemap(rmap, uv[c], scratch_rmap, scaledGridSize) ) {
            CF_ERROR("scaled_remap: upscaleRemap() fails for channel %d", c);
            return false;
          }
          cv::remap(srcc, dstc, scratch_rmap(roi), cv::noArray(),
              interpolation, cv::BORDER_REFLECT101);
        }
      }
      else if ( rmap.empty() && scale == DRIZZLE_SCALE_10x ) {
        srcc(roi).copyTo(dstc);
      }
      else if ( rmap.empty() ) {
        cv::Mat resized;
        cv::resize(srcc, resized, scaledGridSize, 0, 0, interpolation);
        resized(roi).copyTo(dstc);
      }
      else if ( scale == DRIZZLE_SCALE_10x ) {
        cv::remap(srcc, dstc, rmap(roi), cv::noArray(),
            interpolation, cv::BORDER_REFLECT101);
      }
      else {
        if ( !upscaleRemap(rmap, scratch_rmap, scaledGridSize) ) {
          CF_ERROR("scaled_remap: upscaleRemap() fails for channel %d", c);
          return false;
        }
        cv::remap(srcc, dstc, scratch_rmap(roi), cv::noArray(),
            interpolation, cv::BORDER_REFLECT101);
      }

      cv::insertChannel(dstc, dst, c);
    }
  }

  if ( remapped_weights.needed() ) {
    cv::OutputArray no_src = cv::noArray();
    if ( !scaled_remap(src, weights, _rmap, scale, interpolation,
        validROI, no_src, remapped_weights, scratch_rmap) ) {
      return false;
    }
  }

  return true;
}

#else
bool scaled_remap(cv::InputArray src,
    cv::InputArray weights,
    cv::InputArray rmap,
    DRIZZLE_SCALE scale,
    int interpolation,
    const cv::Rect & validROI,
    cv::OutputArray remapped_src,
    cv::OutputArray remapped_weights,
    cv::Mat2f & scratch_rmap,
    const cv::Mat2f uv[/*src.channes()*/])
{
  if ( !uv || src.empty() ) {
    return scaled_remap(src, weights, rmap, scale, interpolation,
        validROI, remapped_src, remapped_weights, scratch_rmap);
  }

  const int cn = src.channels();
  bool has_uv = false;

  for ( int c = 0; c < cn; ++c ) {
    if ( !uv[c].empty() ) {
      if ( uv[c].cols < 1 || uv[c].rows < 1 ) {
        CF_ERROR("scaled_remap: invalid uv[%d] size %dx%d", c, uv[c].cols, uv[c].rows);
        return false;
      }
      has_uv = true;
    }
  }

  if ( !has_uv ) {
    return scaled_remap(src, weights, rmap, scale, interpolation,
        validROI, remapped_src, remapped_weights, scratch_rmap);
  }

  const cv::Size srcSize = src.size();
  const cv::Size gridSize = rmap.empty() ? srcSize : rmap.size();
  const cv::Size scaledGridSize = scale_size(gridSize, scale);

  const cv::Rect roi = validROI.empty() ?
      cv::Rect(0, 0, scaledGridSize.width, scaledGridSize.height) :
      (validROI & cv::Rect(0, 0, scaledGridSize.width, scaledGridSize.height));

  if ( roi.empty() ) {
    CF_ERROR("scaled_remap: empty valid ROI");
    return false;
  }

  if ( !rmap.empty() && rmap.type() != CV_32FC2 ) {
    CF_ERROR("scaled_remap: bad rmap type=%d, expected CV_32FC2", rmap.type());
    return false;
  }

  const cv::Mat2f base_rmap = rmap.empty() ? cv::Mat2f() : rmap.getMat();

  if ( remapped_src.needed() ) {

    remapped_src.create(roi.size(), src.type());
    cv::Mat dst = remapped_src.getMatRef();

    cv::Mat ch_src, ch_dst;

    for ( int c = 0; c < cn; ++c ) {
      cv::extractChannel(src, ch_src, c);

      if ( base_rmap.empty() ) {
        // no rmap gven
        if ( uv[c].empty() && scale == DRIZZLE_SCALE_10x ) {
          ch_src(roi).copyTo(ch_dst);
        }
        else if ( uv[c].empty() ) {
          cv::Mat resized;
          cv::resize(ch_src, resized, scaledGridSize, 0, 0, interpolation);
          resized(roi).copyTo(ch_dst);
        }
        else {
          build_channel_remap_1x(base_rmap, uv[c], srcSize, scaledGridSize, roi, scratch_rmap);
          cv::remap(ch_src, ch_dst, scratch_rmap, cv::noArray(),
              interpolation, cv::BORDER_REFLECT101);
        }
      }
      else if ( scale == DRIZZLE_SCALE_10x ) {
        // rmap is gven
        if ( uv[c].empty() ) {
          cv::remap(ch_src, ch_dst, base_rmap(roi), cv::noArray(),
              interpolation, cv::BORDER_REFLECT101);
        }
        else {
          build_channel_remap_1x(base_rmap, uv[c], srcSize, scaledGridSize, roi, scratch_rmap);
          cv::remap(ch_src, ch_dst, scratch_rmap, cv::noArray(),
              interpolation, cv::BORDER_REFLECT101);
        }
      }
      else {
        // rmap is gven
        if ( !upscaleRemap(base_rmap, uv[c], scratch_rmap, scaledGridSize) ) {
          CF_ERROR("scaled_remap: upscaleRemap() fails for channel %d", c);
          return false;
        }
        cv::remap(ch_src, ch_dst, scratch_rmap(roi), cv::noArray(),
            interpolation, cv::BORDER_REFLECT101);
      }

      cv::insertChannel(ch_dst, dst, c);
    }
  }

  if ( remapped_weights.needed() ) {
    cv::OutputArray no_src = cv::noArray();
    if ( !scaled_remap(src, weights, rmap, scale, interpolation,
        validROI, no_src, remapped_weights, scratch_rmap) ) {
      return false;
    }
  }

  return true;
}
#endif

