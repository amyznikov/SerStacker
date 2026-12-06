/*
 * rgb_drizzle.cc
 *
 *  Created on: Nov 30, 2026
 *      Author: amyznikov
 */
#include "rgb_drizzle.h"
#include <core/proc/pixtype.h>
#include <core/proc/run-loop.h>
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

///////////////////////////////////////////////////////////////////////////////////////////////////////

namespace {

// Precompute pixel weights and the boundaries for Quadratic B-spline interpolation on rmap grid
struct alignas(16) XTap
{
  int x0;
  float wx0;
  float wx1;
  float wx2;
};

static void generate_xtabs(const int grid_width, const int dst_width, const float step_x,
    std::vector<XTap> & xtabs, int & out_x_begin, int & out_x_end)
{
  int x_begin = 0;
  int x_end = dst_width;

  const int max_x = grid_width - 1;
  const float offset_x = 0.5f * step_x - 0.5f;

  xtabs.resize(dst_width);

  for ( int x = 0; x < dst_width; ++x ) {
    const float fx = float(x) * step_x + offset_x;
    const int xc = cvFloor(fx + 0.5f);
    const float dx = fx - xc; // [-0.5, 0.5]

    if( xc - 1 < 0 ) {
      x_begin = x + 1;
    }
    if( xc + 1 > max_x && x < x_end ) {
      x_end = x;
    }

    XTap & tap = xtabs[x];
    tap.x0 = xc - 1;
    tap.wx0 = 0.5f * (0.5f - dx) * (0.5f - dx);
    tap.wx1 = 0.75f - dx * dx;
    tap.wx2 = 0.5f * (0.5f + dx) * (0.5f + dx);
  }

  if( x_begin > x_end ) {
    x_begin = x_end;
  }

  out_x_begin = x_begin;
  out_x_end = x_end;
}

template<class _Tp, class _Tpw, bool _PerChannelCounter>
static ALWAYS_INLINE
void accumulate_pixel(float px, float py, const float jac_det,
    const int src_cols, const int src_rows,
    const float half_drop, const float half_src_step,
    const uint8_t * __restrict src_base, const size_t src_stride,
    const uint8_t * __restrict wmap_base, const size_t wmap_stride,
    float * __restrict accp, float * __restrict cntrp,
    const int src_channels)
{
  constexpr bool has_input_weights = !std::is_void_v<_Tpw>;
  constexpr float weps = std::numeric_limits<float>::min();

  const bool in_bounds = (px >= -0.5f) & (px <= src_cols - 0.5f) & (py >= -0.5f) & (py <= src_rows - 0.5f);

  const int sx0 = cvFloor(px), sy0 = cvFloor(py);
  const int sx1 = sx0 + 1, sy1 = sy0 + 1;
  const int ix0 = std::clamp(sx0, 0, src_cols - 1);
  const int iy0 = std::clamp(sy0, 0, src_rows - 1);
  const int ix1 = std::clamp(sx1, 0, src_cols - 1);
  const int iy1 = std::clamp(sy1, 0, src_rows - 1);

  const _Tp * const __restrict src0 = (const _Tp*) (src_base + iy0 * src_stride);
  const _Tp * const __restrict src1 = (const _Tp*) (src_base + iy1 * src_stride);
  const _Tp * const __restrict s00 = src0 + ix0 * src_channels;
  const _Tp * const __restrict s01 = src0 + ix1 * src_channels;
  const _Tp * const __restrict s10 = src1 + ix0 * src_channels;
  const _Tp * const __restrict s11 = src1 + ix1 * src_channels;

  const float ax0 = px - half_src_step, ax1 = px + half_src_step;
  const float ay0 = py - half_src_step, ay1 = py + half_src_step;
  const float wx0 = in_bounds ? std::max(0.0f, std::min(ax1, sx0 + half_drop) - std::max(ax0, sx0 - half_drop)) : 0.f;
  const float wx1 = in_bounds ? std::max(0.0f, std::min(ax1, sx1 + half_drop) - std::max(ax0, sx1 - half_drop)) : 0.f;
  const float wy0 = in_bounds ? std::max(0.0f, std::min(ay1, sy0 + half_drop) - std::max(ay0, sy0 - half_drop)) : 0.f;
  const float wy1 = in_bounds ? std::max(0.0f, std::min(ay1, sy1 + half_drop) - std::max(ay0, sy1 - half_drop)) : 0.f;

  if constexpr ( !has_input_weights ) {
    const float w00 = wy0 * wx0 * jac_det;
    const float w01 = wy0 * wx1 * jac_det;
    const float w10 = wy1 * wx0 * jac_det;
    const float w11 = wy1 * wx1 * jac_det;
    const float wsm = w00 + w01 + w10 + w11;

    if constexpr ( !_PerChannelCounter ) {
      *cntrp += wsm;
      switch (src_channels) {
        case 1:
          accp[0] += (s00[0] * w00 + s01[0] * w01 + s10[0] * w10 + s11[0] * w11);
          break;
        case 3:
          accp[0] += (s00[0] * w00 + s01[0] * w01 + s10[0] * w10 + s11[0] * w11);
          accp[1] += (s00[1] * w00 + s01[1] * w01 + s10[1] * w10 + s11[1] * w11);
          accp[2] += (s00[2] * w00 + s01[2] * w01 + s10[2] * w10 + s11[2] * w11);
          break;
        default:
          for( int c = 0; c < src_channels; ++c ) {
            accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
          }
          break;
      }
    }
    else { // cntr_channels == src_channels > 1
      switch (src_channels) {
        case 3:
          cntrp[0] += wsm;
          cntrp[1] += wsm;
          cntrp[2] += wsm;
          accp[0] += (s00[0] * w00 + s01[0] * w01 + s10[0] * w10 + s11[0] * w11);
          accp[1] += (s00[1] * w00 + s01[1] * w01 + s10[1] * w10 + s11[1] * w11);
          accp[2] += (s00[2] * w00 + s01[2] * w01 + s10[2] * w10 + s11[2] * w11);
          break;
        default:
          for( int c = 0; c < src_channels; ++c ) {
            cntrp[c] += wsm;
            accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
          }
          break;
      }
    }
  }
  else if constexpr ( !_PerChannelCounter ) { // wmap_channels == 1, cntr_channels == 1
    const _Tpw * const __restrict wm0 = (const _Tpw*) (wmap_base + iy0 * wmap_stride);
    const _Tpw * const __restrict wm1 = (const _Tpw*) (wmap_base + iy1 * wmap_stride);

    const float w00 = wy0 * wx0 * wm0[ix0] * jac_det;
    const float w01 = wy0 * wx1 * wm0[ix1] * jac_det;
    const float w10 = wy1 * wx0 * wm1[ix0] * jac_det;
    const float w11 = wy1 * wx1 * wm1[ix1] * jac_det;
    const float wsm = w00 + w01 + w10 + w11;

    *cntrp += wsm;
    switch (src_channels) {
      case 1:
        accp[0] += (s00[0] * w00 + s01[0] * w01 + s10[0] * w10 + s11[0] * w11);
        break;
      case 3:
        accp[0] += (s00[0] * w00 + s01[0] * w01 + s10[0] * w10 + s11[0] * w11);
        accp[1] += (s00[1] * w00 + s01[1] * w01 + s10[1] * w10 + s11[1] * w11);
        accp[2] += (s00[2] * w00 + s01[2] * w01 + s10[2] * w10 + s11[2] * w11);
        break;
      default:
        for( int c = 0; c < src_channels; ++c ) {
          accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
        }
        break;
    }
  }
  else { // wmap_channels == cntr_channels == src_channels > 1
    const _Tpw * const __restrict m00 = (const _Tpw*) (wmap_base + iy0 * wmap_stride) + ix0 * src_channels;
    const _Tpw * const __restrict m01 = (const _Tpw*) (wmap_base + iy0 * wmap_stride) + ix1 * src_channels;
    const _Tpw * const __restrict m10 = (const _Tpw*) (wmap_base + iy1 * wmap_stride) + ix0 * src_channels;
    const _Tpw * const __restrict m11 = (const _Tpw*) (wmap_base + iy1 * wmap_stride) + ix1 * src_channels;

    const float b00 = wy0 * wx0 * jac_det;
    const float b01 = wy0 * wx1 * jac_det;
    const float b10 = wy1 * wx0 * jac_det;
    const float b11 = wy1 * wx1 * jac_det;

    switch (src_channels) {
      case 3: {
        const float w00_0 = b00 * m00[0], w01_0 = b01 * m01[0], w10_0 = b10 * m10[0], w11_0 = b11 * m11[0];
        const float w00_1 = b00 * m00[1], w01_1 = b01 * m01[1], w10_1 = b10 * m10[1], w11_1 = b11 * m11[1];
        const float w00_2 = b00 * m00[2], w01_2 = b01 * m01[2], w10_2 = b10 * m10[2], w11_2 = b11 * m11[2];

        const float wsm_0 = w00_0 + w01_0 + w10_0 + w11_0;
        const float wsm_1 = w00_1 + w01_1 + w10_1 + w11_1;
        const float wsm_2 = w00_2 + w01_2 + w10_2 + w11_2;

        cntrp[0] += wsm_0;
        cntrp[1] += wsm_1;
        cntrp[2] += wsm_2;

        accp[0] += (s00[0] * w00_0 + s01[0] * w01_0 + s10[0] * w10_0 + s11[0] * w11_0);
        accp[1] += (s00[1] * w00_1 + s01[1] * w01_1 + s10[1] * w10_1 + s11[1] * w11_1);
        accp[2] += (s00[2] * w00_2 + s01[2] * w01_2 + s10[2] * w10_2 + s11[2] * w11_2);
        break;
      }
      default:
        for( int c = 0; c < src_channels; ++c ) {
          const float w00 = b00 * m00[c];
          const float w01 = b01 * m01[c];
          const float w10 = b10 * m10[c];
          const float w11 = b11 * m11[c];
          const float wsm = w00 + w01 + w10 + w11;
          cntrp[c] += wsm;
          accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
        }
        break;
    }
  }
}

} // namespace


template<class _Tp, class _Tpw, bool _PerChannelCounter>
static bool _rgb_drizzle_core(cv::InputArray _src_image,
    cv::InputOutputArray _acc,
    cv::InputOutputArray _cntr,
    cv::InputArray _rmap,
    cv::InputArray weights,
    float drop_size,
    float accScale, // ratio of acc pixel size / src pixel size
    const cv::Point & accTopLeft)
{
  constexpr bool has_weights = !std::is_void_v<_Tpw>;

  if( _src_image.empty() ) {
    CF_ERROR("Bad _src_image: empty");
    return false;
  }

  if( _acc.empty() ) {
    CF_ERROR("Bad _acc: not initialized");
    return false;
  }

  if( _cntr.empty() ) {
    CF_ERROR("Bad _cntr: not initialized");
    return false;
  }

  if( accScale < 1.0f ) {
    CF_ERROR("Downscaling is not supported in 2x2 drizzle (scale=%f < 1.0)", accScale);
    return false;
  }

  if constexpr ( has_weights ) {
    if( weights.size() != _src_image.size() ) {
      CF_ERROR("Bad weights size: %dx%d. Must match src size %dx%d",
          weights.cols(), weights.rows(), _src_image.cols(), _src_image.rows());
      return false;
    }
  }

  const int src_channels = _src_image.channels();
  const int acc_channels = _acc.channels();
  const int cntr_channels = _cntr.channels();
  const int wmap_channels = has_weights ? weights.channels() : 1;

  if( src_channels != acc_channels ) {
    CF_ERROR("Bad src image channels: %d. Must be acc_channels=%d", src_channels, acc_channels);
    return false;
  }

  if constexpr ( !_PerChannelCounter ) {
    if( cntr_channels != 1 ) {
      CF_ERROR("Bad cntr channels: %d. Expected 1", cntr_channels);
      return false;
    }
    if constexpr ( has_weights ) {
      if( wmap_channels != 1 ) {
        CF_ERROR("Bad wmap channels: %d. Expected 1", wmap_channels);
        return false;
      }
    }
  }
  else {
    if( cntr_channels != acc_channels ) {
      CF_ERROR("Bad cntr channels: %d. Must be acc_channels=%d", cntr_channels, acc_channels);
      return false;
    }
    if constexpr ( has_weights ) {
      if( wmap_channels != src_channels ) {
        CF_ERROR("Bad wmap channels: %d. Must be src_channels=%d", wmap_channels, src_channels);
        return false;
      }
    }
  }

  // Grid size in 1:1 unscaled coordinates (defined by rmap if present, otherwise by src)
  const cv::Mat2f rmap = _rmap.empty() ? cv::Mat2f() : _rmap.getMat();
  const cv::Size gridSize = rmap.empty() ? _src_image.size() : rmap.size();
  const cv::Size dstSize(cvFloor(gridSize.width * accScale + 1e-4f), cvFloor(gridSize.height * accScale + 1e-4f));
  if ( dstSize.width <= 0 || dstSize.height <= 0 ) {
    CF_ERROR("Invalid scaled dstSize (%dx%d)", dstSize.width, dstSize.height);
    return false;
  }

  const cv::Rect accFullRect(0, 0, _acc.cols(), _acc.rows());
  const cv::Rect dstFullRect(accTopLeft.x, accTopLeft.y, dstSize.width, dstSize.height);
  const cv::Rect accValidRect = dstFullRect & accFullRect;
  if( accValidRect.empty() ) {
    // Completely outside accumulator boundaries - nothing to accumulate
    return true;
  }

  const cv::Mat src = _src_image.getMat();
  const uint8_t * const __restrict src_base = src.ptr();
  const size_t src_stride = src.step;

  const cv::Mat wmap = has_weights ? weights.getMat() : cv::Mat();
  const uint8_t * const __restrict wmap_base = has_weights ? wmap.ptr() : nullptr;
  const size_t wmap_stride = has_weights ? wmap.step : 0;

  cv::Mat & acc = _acc.getMatRef();
  uint8_t * const __restrict acc_base = acc.ptr();
  const size_t acc_stride = acc.step;

  cv::Mat & cntr = _cntr.getMatRef();
  uint8_t * const __restrict cntr_base = cntr.ptr();
  const size_t cntr_stride = cntr.step;

  const uint8_t * const __restrict rmap_base = rmap.empty() ? nullptr : rmap.ptr();
  const size_t rmap_stride = rmap.empty() ? 0 : rmap.step;

  const int src_rows = src.rows;
  const int src_cols = src.cols;
  const int grid_rows = gridSize.height;
  const int grid_cols = gridSize.width;
  const float src_step = 1.0f / accScale;

  // Quadratic B-spline interpolation tables over full dstSize, sliced to validRect
  std::vector<XTap> xtabs;
  int raw_x_begin = 0, raw_x_end = dstSize.width;
  if ( rmap_base ) {
    generate_xtabs(grid_cols, dstSize.width, src_step, xtabs, raw_x_begin, raw_x_end);
  }

  // Offset of validRect inside dstRect (in scaled accumulator pixels)
  const int local_x0 = accValidRect.x - accTopLeft.x;
  const int local_x1 = local_x0 + accValidRect.width;
  const int x_begin = std::clamp(raw_x_begin, local_x0, local_x1);
  const int x_end = std::clamp(raw_x_end, local_x0, local_x1);

  const XTap * const __restrict xtabsp = xtabs.data();

  parallel_for(accValidRect.y, accValidRect.y + accValidRect.height, [=](const auto & range) {

    const float half_drop = 0.5f * drop_size;
    const float half_src_step = 0.5f * src_step;
    const float offset_x = 0.5f * src_step - 0.5f;
    const float offset_y = 0.5f * src_step - 0.5f;
    const int cn = src_channels;
    const int cstep = _PerChannelCounter ? src_channels : 1;
    const int xbeg = x_begin;
    const int xend = x_end;
    const int max_gx = grid_cols - 1;
    const int max_gy = grid_rows - 1;

    for ( int acc_y = rbegin(range); acc_y < rend(range); ++acc_y ) {
      const int ly = acc_y - accTopLeft.y;
      const float rmap_y = ly * src_step + offset_y;

      float * __restrict accp = (float *)(acc_base + acc_y * acc_stride) + accValidRect.x * cn;
      float * __restrict cntrp = (float *)(cntr_base + acc_y * cntr_stride) + accValidRect.x * cstep;

      if ( !rmap_base ) { // no remap
        for ( int lx = local_x0; lx < local_x1; ++lx, accp += cn, cntrp += cstep ) {
          const float rmap_x = lx * src_step + offset_x;
          accumulate_pixel<_Tp, _Tpw, _PerChannelCounter>(rmap_x, rmap_y, 1.f, src_cols, src_rows,
              half_drop, half_src_step,
              src_base, src_stride,
              wmap_base, wmap_stride,
              accp, cntrp,
              cn);
        }
      }
      else { // Quadratic B-spline interpolation on rmap grid
        const int yc = cvFloor(rmap_y + 0.5f);
        const float dy = rmap_y - yc;// [-0.5, 0.5]

        const int y0 = std::max(0, std::min(yc - 1, max_gy));
        const int y1 = std::max(0, std::min(yc, max_gy));
        const int y2 = std::max(0, std::min(yc + 1, max_gy));

        const cv::Vec2f * __restrict rmp0 = (const cv::Vec2f *)(rmap_base + y0 * rmap_stride);
        const cv::Vec2f * __restrict rmp1 = (const cv::Vec2f *)(rmap_base + y1 * rmap_stride);
        const cv::Vec2f * __restrict rmp2 = (const cv::Vec2f *)(rmap_base + y2 * rmap_stride);

        const float wy0 = 0.5f * (0.5f - dy) * (0.5f - dy);
        const float wy1 = 0.75f - dy * dy;
        const float wy2 = 0.5f * (0.5f + dy) * (0.5f + dy);

        // Left edge with bounds checking
        for ( int lx = local_x0; lx < xbeg; ++lx, accp += cn, cntrp += cstep ) {
          const XTap & t = xtabsp[lx];
          const int x0 = std::max(0, std::min(t.x0, max_gx));
          const int x1 = std::max(0, std::min(t.x0 + 1, max_gx));
          const int x2 = std::max(0, std::min(t.x0 + 2, max_gx));

          const cv::Vec2f v0 = rmp0[x0] * t.wx0 + rmp0[x1] * t.wx1 + rmp0[x2] * t.wx2;
          const cv::Vec2f v1 = rmp1[x0] * t.wx0 + rmp1[x1] * t.wx1 + rmp1[x2] * t.wx2;
          const cv::Vec2f v2 = rmp2[x0] * t.wx0 + rmp2[x1] * t.wx1 + rmp2[x2] * t.wx2;
          const cv::Vec2f p = v0 * wy0 + v1 * wy1 + v2 * wy2;

          accumulate_pixel<_Tp, _Tpw, _PerChannelCounter>(p[0], p[1], 1.f, src_cols, src_rows,
              half_drop, half_src_step,
              src_base, src_stride,
              wmap_base, wmap_stride,
              accp, cntrp,
              cn);
        }

        // Central zone with no branching, sequential memory access
        for ( int lx = xbeg; lx < xend; ++lx, accp += cn, cntrp += cstep ) {
          const XTap & t = xtabsp[lx];
          const cv::Vec2f * __restrict p0 = rmp0 + t.x0;
          const cv::Vec2f * __restrict p1 = rmp1 + t.x0;
          const cv::Vec2f * __restrict p2 = rmp2 + t.x0;

          const cv::Vec2f v0 = p0[0] * t.wx0 + p0[1] * t.wx1 + p0[2] * t.wx2;
          const cv::Vec2f v1 = p1[0] * t.wx0 + p1[1] * t.wx1 + p1[2] * t.wx2;
          const cv::Vec2f v2 = p2[0] * t.wx0 + p2[1] * t.wx1 + p2[2] * t.wx2;
          const cv::Vec2f p = v0 * wy0 + v1 * wy1 + v2 * wy2;

          // Analytical derivatives of a quadratic B-spline with respect to the nodes in rmap:
          // d/dx of the B-spline weights: wx0' = -(0.5 - dx), wx1' = -2*dx, wx2' = (0.5 + dx)
          // But an even simpler and faster is to use the difference between the
          // outer nodes of the B-spline: (p[2] - p[0]) * 0.5f:
          // |det(J)| = |dx/du * dy/dv - dx/dv * dy/du|
          const cv::Vec2f d_gx = 0.5f * ((p0[2] - p0[0]) * wy0 + (p1[2] - p1[0]) * wy1 + (p2[2] - p2[0]) * wy2);
          const cv::Vec2f d_gy = 0.5f * (v2 - v0);
          const float jac_det = std::abs(d_gx[0] * d_gy[1] - d_gx[1] * d_gy[0]);

          accumulate_pixel<_Tp, _Tpw, _PerChannelCounter>(p[0], p[1], jac_det, src_cols, src_rows,
              half_drop, half_src_step,
              src_base, src_stride,
              wmap_base, wmap_stride,
              accp, cntrp,
              cn);
        }

        // Right edge with bounds checking
        for ( int lx = xend; lx < local_x1; ++lx, accp += cn, cntrp += cstep ) {
          const XTap & t = xtabsp[lx];
          const int x0 = std::max(0, std::min(t.x0, max_gx));
          const int x1 = std::max(0, std::min(t.x0 + 1, max_gx));
          const int x2 = std::max(0, std::min(t.x0 + 2, max_gx));

          const cv::Vec2f v0 = rmp0[x0] * t.wx0 + rmp0[x1] * t.wx1 + rmp0[x2] * t.wx2;
          const cv::Vec2f v1 = rmp1[x0] * t.wx0 + rmp1[x1] * t.wx1 + rmp1[x2] * t.wx2;
          const cv::Vec2f v2 = rmp2[x0] * t.wx0 + rmp2[x1] * t.wx1 + rmp2[x2] * t.wx2;
          const cv::Vec2f p = v0 * wy0 + v1 * wy1 + v2 * wy2;

          accumulate_pixel<_Tp, _Tpw, _PerChannelCounter>(p[0], p[1], 1.f, src_cols, src_rows,
              half_drop, half_src_step,
              src_base, src_stride,
              wmap_base, wmap_stride,
              accp, cntrp,
              cn);
        }
      }
    }
  });

  return true;
}

template<class _Tp>
static bool _rgb_drizzle_dispatch_weights(cv::InputArray src,
    cv::InputOutputArray acc, cv::InputOutputArray cntr,
    cv::InputArray rmap,
    cv::InputArray weights,
    float dropSize,
    float accScale, // ratio of acc pixel size / src pixel size
    const cv::Point & accTopLeft)
{
  const int src_channels = src.channels();
  const int cntr_channels = cntr.channels();

  if( weights.empty() ) {
    if( cntr_channels == 1 ) {
      return _rgb_drizzle_core<_Tp, void, false>(src, acc, cntr, rmap, weights, dropSize, accScale, accTopLeft);
    }
    if( cntr_channels == src_channels ) {
      return _rgb_drizzle_core<_Tp, void, true>(src, acc, cntr, rmap, weights, dropSize, accScale, accTopLeft);
    }
    CF_ERROR("Bad cntr channels: %d. Must be 1 or src_channels=%d", cntr_channels, src_channels);
    return false;
  }
  const int wmap_channels = weights.channels();
  if( wmap_channels == 1 && cntr_channels == 1 ) {
    switch (weights.type()) {
      case CV_8UC1:
        return _rgb_drizzle_core<_Tp, uint8_t, false>(src, acc, cntr, rmap, weights, dropSize, accScale, accTopLeft);
      case CV_32FC1:
        return _rgb_drizzle_core<_Tp, float, false>(src, acc, cntr, rmap, weights, dropSize, accScale, accTopLeft);
      default:
        break;
    }
  }
  else if( wmap_channels == src_channels && cntr_channels == src_channels ) {
    switch (weights.depth()) {
      case CV_8U:
        return _rgb_drizzle_core<_Tp, uint8_t, true>(src, acc, cntr, rmap, weights, dropSize, accScale, accTopLeft);
      case CV_32F:
        return _rgb_drizzle_core<_Tp, float, true>(src, acc, cntr, rmap, weights, dropSize, accScale, accTopLeft);
      default:
        break;
    }
  }
  else {
    CF_ERROR("Mismatched channels: src=%d, weights=%d, cntr=%d",
        src_channels, wmap_channels, cntr_channels);
    return false;
  }
  CF_ERROR("Not supported weights type=%d in rgb_drizzle_accumulate (expected CV_8U or CV_32F)", weights.type());
  return false;
}

bool rgb_drizzle_accumulate(cv::InputArray src, cv::InputArray weights,
    cv::InputOutputArray acc, cv::InputOutputArray cntr,
    cv::InputArray rmap,
    double dropSize,
    double accScale, // ratio of accumulator pixel size / src pixel size
    const cv::Point & accTopLeft)
{
  INSTRUMENT_REGION("");
  if( src.empty() || src.channels() != acc.channels() ) {
    CF_ERROR("src channels==%d not match to acc.channels=%d", src.channels(), acc.channels());
    return false;
  }
  if( acc.empty() || cntr.empty() || acc.size() != cntr.size() ) {
    CF_ERROR("Invalid or mismatched accumulator (%dx%d) and counter (%dx%d) sizes",
        acc.cols(), acc.rows(), cntr.cols(), cntr.rows());
    return false;
  }
  if( !weights.empty() && weights.size() != src.size() ) {
    CF_ERROR("Invalid weights size (%dx%d) for src size (%dx%d)", weights.cols(), weights.rows(),
        src.cols(), src.rows());
    return false;
  }

  if( !rmap.empty() && rmap.type() != CV_32FC2 ) {
    CF_ERROR("Bad rmap type=%d. Mustg CV_32FC2", rmap.type());
    return false;
  }

  CV_DISPATCH(src.depth(), _rgb_drizzle_dispatch_weights,
      src, acc, cntr, rmap, weights, float(dropSize), float(accScale), accTopLeft);

  CF_ERROR("APP BUG: BAD srcImage.depth()=%d", src.depth());
  return false;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////

template<class _Tp, class _Tpm>
static void _rgb_drizzle_compute_core(cv::InputArray _acc, cv::InputArray _cntr,
    cv::OutputArray avg, cv::OutputArray mask, float scale)
{
  constexpr bool need_avg = !std::is_void_v<_Tp>;
  constexpr bool need_mask = !std::is_void_v<_Tpm>;
  constexpr float eps = 1e-5f;

  static_assert(!need_mask || std::is_same_v<_Tpm, uint8_t> || std::is_same_v<_Tpm, float>,
      "Unsupported mask type: only uint8_t and float are supported");

  if constexpr ( !need_avg && !need_mask ) {
    return;
  }
  else {
    const cv::Mat acc = _acc.getMat();
    const cv::Mat cntr = _cntr.getMat();

    const cv::Size size = acc.size();
    const int acc_channels = acc.channels();
    const int cntr_channels = cntr.channels();

    cv::Mat dst_avg;
    if constexpr ( need_avg ) {
      avg.create(size, CV_MAKETYPE(cv::DataType<_Tp>::depth, acc_channels));
      dst_avg = avg.getMatRef();
    }

    cv::Mat dst_mask;
    if constexpr ( need_mask ) {
      mask.create(size, CV_MAKETYPE(cv::DataType<_Tpm>::depth, 1));
      dst_mask = mask.getMatRef();
    }

    const uint8_t * const acc_base = acc.ptr();
    const size_t acc_stride = acc.step;
    const uint8_t * const cntr_base = cntr.ptr();
    const size_t cntr_stride = cntr.step;

    uint8_t * const avg_base = need_avg ? dst_avg.ptr() : nullptr;
    const size_t avg_stride = need_avg ? dst_avg.step : 0;
    uint8_t * const msk_base = need_mask ? dst_mask.ptr() : nullptr;
    const size_t msk_stride = need_mask ? dst_mask.step : 0;

    parallel_for(0, size.height, [=](const auto & range) {
      for ( int y = rbegin(range); y < rend(range); ++y ) {

        const float * cntrp = (const float *)(cntr_base + y * cntr_stride);
        const float * accp = (const float *)(acc_base + y * acc_stride);
        _Tp * __restrict avgp = need_avg ? (_Tp *)(avg_base + y * avg_stride) : nullptr;
        _Tpm * __restrict mskp = need_mask ? (_Tpm *)(msk_base + y * msk_stride) : nullptr;

        if constexpr ( need_avg ) {
          if ( acc_channels == cntr_channels ) {
            const int xmax = size.width * acc_channels;
            for ( int x = 0; x < xmax; ++x ) {
              const float w = cntrp[x];
              avgp[x] = cv::saturate_cast<_Tp>(w > eps ? accp[x] * scale / w : 0.f);
            }
          }
          else {
            const int xmax = size.width;
            for ( int x = 0; x < xmax; ++x, accp += acc_channels, avgp += acc_channels ) {
              const float w = cntrp[x];
              for ( int c = 0; c < acc_channels; ++c ) {
                avgp[c] = cv::saturate_cast<_Tp>(w > eps ? accp[c] * scale / w : 0.f);
              }
            }
          }
        }

        if constexpr ( need_mask ) {
          const int xmax = size.width;
          if ( cntr_channels == 1 ) {
            for ( int x = 0; x < xmax; ++x ) {
              if constexpr ( std::is_same_v<_Tpm, uint8_t> ) {
                mskp[x] = cntrp[x] > 0 ? 255 : 0;
              }
              else {
                mskp[x] = cntrp[x];
              }
            }
          }
          else {
            for ( int x = 0; x < xmax; ++x, cntrp += cntr_channels ) {
              float w = cntrp[0];
              for ( int c = 1; c < cntr_channels; ++c ) {
                w = std::max(w, cntrp[c]);
              }
              if constexpr ( std::is_same_v<_Tpm, uint8_t> ) {
                mskp[x] = w > 0 ? 255 : 0;
              }
              else {
                mskp[x] = w;
              }
            }
          }
        }
      }
    });
  }
}

template<class _Tp>
static bool _rgb_drizzle_dispatch_mask(cv::InputArray acc, cv::InputArray cntr,
    cv::OutputArray avg, cv::OutputArray mask, float scale, int mdepth)
{
  if( !mask.needed() ) {
    if constexpr ( !std::is_void_v<_Tp> ) {
      _rgb_drizzle_compute_core<_Tp, void>(acc, cntr, avg, mask, scale);
    }
    return true;
  }

  switch (mdepth) {
    case CV_8U:
      _rgb_drizzle_compute_core<_Tp, uint8_t>(acc, cntr, avg, mask, scale);
      return true;
    case CV_32F:
      _rgb_drizzle_compute_core<_Tp, float>(acc, cntr, avg, mask, scale);
      return true;
    default:
      CF_ERROR("Invalid mask depth=%d in rgb_drizzle_compute (expected CV_8U or CV_32F)", mdepth);
      return false;
  }
}

bool rgb_drizzle_compute(cv::InputArray _acc, cv::InputArray _cntr,
    cv::OutputArray avg, cv::OutputArray mask,
    double dscale, int ddepth,
    const cv::Rect & crop)
{
  const bool need_avg = avg.needed();
  const bool need_mask = mask.needed();

  if ( !need_avg && !need_mask ) {
    return true;
  }

  if ( _acc.empty() || _cntr.empty() || _acc.size() != _cntr.size() ) {
    CF_ERROR("Invalid or mismatched accumulator (%dx%d) and counter (%dx%d) sizes",
        _acc.cols(), _acc.rows(), _cntr.cols(), _cntr.rows());
    return false;
  }

  if ( _acc.depth() != CV_32F || _cntr.depth() != CV_32F ) {
    CF_ERROR("Bad acc (%d) or cntr (%d) depth: expected CV_32F", _acc.depth(), _cntr.depth());
    return false;
  }

  int mdepth = CV_8U;
  if ( need_mask ) {
    if ( mask.fixedType() ) {
      mdepth = mask.depth();
    }
    if ( mdepth != CV_8U && mdepth != CV_32F ) {
      CF_ERROR("Invalid mask depth=%d in rgb_drizzle_compute (expected CV_8U or CV_32F)", mdepth);
      return false;
    }
  }

  const cv::Rect full_rect(0, 0, _acc.cols(), _acc.rows());
  const cv::Rect roi = crop.empty() ? full_rect : (crop & full_rect);
  if ( roi.empty() ) {
    CF_ERROR("Requested crop (%d,%d %dx%d) is outside accumulator (%dx%d)",
        crop.x, crop.y, crop.width, crop.height, _acc.cols(), _acc.rows());
    return false;
  }

  const cv::Mat acc = _acc.getMat()(roi);
  const cv::Mat cntr = _cntr.getMat()(roi);

  if ( !need_avg ) {
    return _rgb_drizzle_dispatch_mask<void>(acc, cntr, avg, mask, float(dscale), mdepth);
  }

  if ( avg.fixedType() ) {
    ddepth = avg.depth();
  }
  else if ( ddepth < 0 ) {
    ddepth = CV_32F;
  }

  CV_DISPATCH(ddepth, _rgb_drizzle_dispatch_mask, acc, cntr, avg, mask, float(dscale), mdepth);
  CF_ERROR("APP BUG: BAD ddepth=%d encountered in rgb_drizzle_compute", ddepth);

  return false;
}

