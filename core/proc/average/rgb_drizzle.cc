/*
 * rgb_drizzle.cc
 *
 *  Created on: Nov 30, 2026
 *      Author: amyznikov
 */
#include "rgb_drizzle.h"
#include <core/proc/pixtype.h>
#include <core/proc/run-loop.h>
#include <opencv2/core/hal/intrin.hpp>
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

#ifndef CV_LIKELY
#if defined(__GNUC__) || defined(__clang__)
#  define CV_LIKELY(x) __builtin_expect(!!(x), 1)
#else
#  define CV_LIKELY(x) (x)
#endif
#endif // CV_LIKELY
///////////////////////////////////////////////////////////////////////////////////////////////////////

namespace {

struct XTabsSoA
{
  std::vector<int> x0;
  std::vector<float> wx0;
  std::vector<float> wx1;
  std::vector<float> wx2;

  void resize(size_t n)
  {
    x0.resize(n);
    wx0.resize(n);
    wx1.resize(n);
    wx2.resize(n);
  }
};

static void generate_xtabs(const int grid_width, const int dst_width, const float step_x,
    XTabsSoA & xtabs, int & out_x_begin, int & out_x_end)
{
  int x_begin = 0;
  int x_end = dst_width;

  const int max_x = grid_width - 1;
  const float offset_x = 0.5f * step_x - 0.5f;

  xtabs.resize(dst_width);

  int * __restrict x0p = xtabs.x0.data();
  float * __restrict wx0p = xtabs.wx0.data();
  float * __restrict wx1p = xtabs.wx1.data();
  float * __restrict wx2p = xtabs.wx2.data();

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

    x0p[x] = xc - 1;
    wx0p[x] = 0.5f * (0.5f - dx) * (0.5f - dx);
    wx1p[x] = 0.75f - dx * dx;
    wx2p[x] = 0.5f * (0.5f + dx) * (0.5f + dx);
  }

  if( x_begin > x_end ) {
    x_begin = x_end;
  }

  out_x_begin = x_begin;
  out_x_end = x_end;
}

template<class _Tp>
static ALWAYS_INLINE
cv::v_float32x4 load_pixel_as_f32x4(const _Tp * __restrict ptr)
{
  if constexpr ( std::is_same_v<_Tp, float> ) {
    return cv::vx_load(ptr);
  }
  else if constexpr ( std::is_same_v<_Tp, uint8_t> ) {
    return cv::v_cvt_f32(cv::v_reinterpret_as_s32(cv::vx_load_expand_q(ptr)));
  }
  else if constexpr ( std::is_same_v<_Tp, uint16_t> ) {
    return cv::v_cvt_f32(cv::v_reinterpret_as_s32(cv::vx_load_expand(ptr)));
  }
  else if constexpr ( std::is_same_v<_Tp, int16_t> ) {
    return cv::v_cvt_f32(cv::vx_load_expand(ptr));
  }
  else if constexpr ( std::is_same_v<_Tp, int32_t> ) {
    return cv::v_cvt_f32(cv::vx_load(ptr));
  }
  else {
    return cv::v_float32x4(float(ptr[0]), float(ptr[1]), float(ptr[2]), 0.f);
  }
}

template<class _Tp, class _Tpw, bool _PerChannelCounter, int src_channels>
static ALWAYS_INLINE
void accumulate_pixel(float px, float py, const float jac_det,
    const int src_cols, const int src_rows,
    const float half_drop, const float half_src_step,
    const uint8_t * __restrict src_base, const size_t src_stride,
    const uint8_t * __restrict wmap_base, const size_t wmap_stride,
    float * __restrict accp, float * __restrict cntrp)
{
  constexpr bool has_input_weights = !std::is_void_v<_Tpw>;

  const int sx0 = cvFloor(px);
  const int sy0 = cvFloor(py);
  const int sx1 = sx0 + 1;
  const int sy1 = sy0 + 1;

  const float ax0 = px - half_src_step, ax1 = px + half_src_step;
  const float ay0 = py - half_src_step, ay1 = py + half_src_step;

  // Fast-path: strictly inside image bounds (safe for 4-element SIMD loads even for 3-channel BGR)
  //if ( CV_LIKELY(sx0 >= 0 && sx0 < src_cols - 2 && sy0 >= 0 && sy0 < src_rows - 1) ) {
  if ( CV_LIKELY(unsigned(sx0) < unsigned(src_cols - 1) && unsigned(sy0) < unsigned(src_rows - 1)) ) {

    const _Tp * const __restrict src0 = (const _Tp*) (src_base + sy0 * src_stride);
    const _Tp * const __restrict src1 = (const _Tp*) (src_base + sy1 * src_stride);
    const _Tp * const __restrict s00 = src0 + sx0 * src_channels;
    const _Tp * const __restrict s01 = src0 + sx1 * src_channels;
    const _Tp * const __restrict s10 = src1 + sx0 * src_channels;
    const _Tp * const __restrict s11 = src1 + sx1 * src_channels;

    const float wx0 = std::max(0.0f, std::min(ax1, sx0 + half_drop) - std::max(ax0, sx0 - half_drop));
    const float wx1 = std::max(0.0f, std::min(ax1, sx1 + half_drop) - std::max(ax0, sx1 - half_drop));
    const float wy0 = std::max(0.0f, std::min(ay1, sy0 + half_drop) - std::max(ay0, sy0 - half_drop));
    const float wy1 = std::max(0.0f, std::min(ay1, sy1 + half_drop) - std::max(ay0, sy1 - half_drop));

    if constexpr ( !has_input_weights ) {
      const float w00 = wy0 * wx0 * jac_det;
      const float w01 = wy0 * wx1 * jac_det;
      const float w10 = wy1 * wx0 * jac_det;
      const float w11 = wy1 * wx1 * jac_det;
      const float wsm = (w00 + w01 + w10 + w11);

      if constexpr ( !_PerChannelCounter ) {
        *cntrp += wsm;
      }
      else {
        for( int c = 0; c < src_channels; ++c ) {
          cntrp[c] += wsm;
        }
      }

      if constexpr ( src_channels == 3 ) {
        const cv::v_float32x4 v00 = load_pixel_as_f32x4(s00);
        const cv::v_float32x4 v01 = load_pixel_as_f32x4(s01);
        const cv::v_float32x4 v10 = load_pixel_as_f32x4(s10);
        const cv::v_float32x4 v11 = load_pixel_as_f32x4(s11);

        const float save3 = accp[3];
        cv::v_float32x4 v_acc = cv::vx_load(accp);
        v_acc = cv::v_fma(v00, cv::vx_setall_f32(w00), v_acc);
        v_acc = cv::v_fma(v01, cv::vx_setall_f32(w01), v_acc);
        v_acc = cv::v_fma(v10, cv::vx_setall_f32(w10), v_acc);
        v_acc = cv::v_fma(v11, cv::vx_setall_f32(w11), v_acc);
        cv::v_store(accp, v_acc);
        accp[3] = save3;
      }
      else {
        for( int c = 0; c < src_channels; ++c ) {
          accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
        }
      }
      return;
    }
    else if constexpr ( !_PerChannelCounter ) { // wmap_channels == 1, cntr_channels == 1
      const _Tpw * const __restrict wm0 = (const _Tpw*) (wmap_base + sy0 * wmap_stride);
      const _Tpw * const __restrict wm1 = (const _Tpw*) (wmap_base + sy1 * wmap_stride);

      const float w00 = wy0 * wx0 * wm0[sx0] * jac_det;
      const float w01 = wy0 * wx1 * wm0[sx1] * jac_det;
      const float w10 = wy1 * wx0 * wm1[sx0] * jac_det;
      const float w11 = wy1 * wx1 * wm1[sx1] * jac_det;
      const float wsm = (w00 + w01 + w10 + w11);

      *cntrp += wsm;
      if constexpr ( src_channels == 3 ) {
        const cv::v_float32x4 v00 = load_pixel_as_f32x4(s00);
        const cv::v_float32x4 v01 = load_pixel_as_f32x4(s01);
        const cv::v_float32x4 v10 = load_pixel_as_f32x4(s10);
        const cv::v_float32x4 v11 = load_pixel_as_f32x4(s11);

        const float save3 = accp[3];
        cv::v_float32x4 v_acc = cv::vx_load(accp);
        v_acc = cv::v_fma(v00, cv::vx_setall_f32(w00), v_acc);
        v_acc = cv::v_fma(v01, cv::vx_setall_f32(w01), v_acc);
        v_acc = cv::v_fma(v10, cv::vx_setall_f32(w10), v_acc);
        v_acc = cv::v_fma(v11, cv::vx_setall_f32(w11), v_acc);
        cv::v_store(accp, v_acc);
        accp[3] = save3;
      }
      else {
        for( int c = 0; c < src_channels; ++c ) {
          accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
        }
      }
      return;
    }
    else { // wmap_channels == cntr_channels == src_channels > 1
      const _Tpw * const __restrict m00 = (const _Tpw*) (wmap_base + sy0 * wmap_stride) + sx0 * src_channels;
      const _Tpw * const __restrict m01 = (const _Tpw*) (wmap_base + sy0 * wmap_stride) + sx1 * src_channels;
      const _Tpw * const __restrict m10 = (const _Tpw*) (wmap_base + sy1 * wmap_stride) + sx0 * src_channels;
      const _Tpw * const __restrict m11 = (const _Tpw*) (wmap_base + sy1 * wmap_stride) + sx1 * src_channels;

      const float b00 = wy0 * wx0 * jac_det;
      const float b01 = wy0 * wx1 * jac_det;
      const float b10 = wy1 * wx0 * jac_det;
      const float b11 = wy1 * wx1 * jac_det;

      if constexpr ( src_channels == 3 ) {
        const cv::v_float32x4 w00 = cv::v_mul(cv::vx_setall_f32(b00), load_pixel_as_f32x4(m00));
        const cv::v_float32x4 w01 = cv::v_mul(cv::vx_setall_f32(b01), load_pixel_as_f32x4(m01));
        const cv::v_float32x4 w10 = cv::v_mul(cv::vx_setall_f32(b10), load_pixel_as_f32x4(m10));
        const cv::v_float32x4 w11 = cv::v_mul(cv::vx_setall_f32(b11), load_pixel_as_f32x4(m11));

        const cv::v_float32x4 wsm = cv::v_add(cv::v_add(w00, w01), cv::v_add(w10, w11));
        const float save_c3 = cntrp[3];
        cv::v_store(cntrp, cv::v_add(cv::vx_load(cntrp), wsm));
        cntrp[3] = save_c3;

        const float save_a3 = accp[3];
        cv::v_float32x4 v_acc = cv::vx_load(accp);
        v_acc = cv::v_fma(load_pixel_as_f32x4(s00), w00, v_acc);
        v_acc = cv::v_fma(load_pixel_as_f32x4(s01), w01, v_acc);
        v_acc = cv::v_fma(load_pixel_as_f32x4(s10), w10, v_acc);
        v_acc = cv::v_fma(load_pixel_as_f32x4(s11), w11, v_acc);
        cv::v_store(accp, v_acc);
        accp[3] = save_a3;
      }
      else {
        for( int c = 0; c < src_channels; ++c ) {
          const float w00 = b00 * m00[c];
          const float w01 = b01 * m01[c];
          const float w10 = b10 * m10[c];
          const float w11 = b11 * m11[c];
          const float wsm = (w00 + w01 + w10 + w11);
          cntrp[c] += wsm;
          accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
        }
      }
      return;
    }
  }

  // Fallback for image boundary pixels (with std::clamp and in_bounds)
  const float in_bounds = float(((px >= -0.5f) & (px <= src_cols - 0.5f) & (py >= -0.5f) & (py <= src_rows - 0.5f)));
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

  const float wx0 = in_bounds * std::max(0.0f, std::min(ax1, sx0 + half_drop) - std::max(ax0, sx0 - half_drop));
  const float wx1 = in_bounds * std::max(0.0f, std::min(ax1, sx1 + half_drop) - std::max(ax0, sx1 - half_drop));
  const float wy0 = in_bounds * std::max(0.0f, std::min(ay1, sy0 + half_drop) - std::max(ay0, sy0 - half_drop));
  const float wy1 = in_bounds * std::max(0.0f, std::min(ay1, sy1 + half_drop) - std::max(ay0, sy1 - half_drop));

  if constexpr ( !has_input_weights ) {
    const float w00 = wy0 * wx0 * jac_det;
    const float w01 = wy0 * wx1 * jac_det;
    const float w10 = wy1 * wx0 * jac_det;
    const float w11 = wy1 * wx1 * jac_det;
    const float wsm = (w00 + w01 + w10 + w11);

    if constexpr ( !_PerChannelCounter ) {
      *cntrp += wsm;
      for( int c = 0; c < src_channels; ++c ) {
        accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
      }
    }
    else {
      for( int c = 0; c < src_channels; ++c ) {
        cntrp[c] += wsm;
        accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
      }
    }
  }
  else if constexpr ( !_PerChannelCounter ) {
    const _Tpw * const __restrict wm0 = (const _Tpw*) (wmap_base + iy0 * wmap_stride);
    const _Tpw * const __restrict wm1 = (const _Tpw*) (wmap_base + iy1 * wmap_stride);

    const float w00 = wy0 * wx0 * wm0[ix0] * jac_det;
    const float w01 = wy0 * wx1 * wm0[ix1] * jac_det;
    const float w10 = wy1 * wx0 * wm1[ix0] * jac_det;
    const float w11 = wy1 * wx1 * wm1[ix1] * jac_det;
    const float wsm = (w00 + w01 + w10 + w11);
    *cntrp += wsm;
    for( int c = 0; c < src_channels; ++c ) {
      accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
    }
  }
  else {
    const _Tpw * const __restrict m00 = (const _Tpw*) (wmap_base + iy0 * wmap_stride) + ix0 * src_channels;
    const _Tpw * const __restrict m01 = (const _Tpw*) (wmap_base + iy0 * wmap_stride) + ix1 * src_channels;
    const _Tpw * const __restrict m10 = (const _Tpw*) (wmap_base + iy1 * wmap_stride) + ix0 * src_channels;
    const _Tpw * const __restrict m11 = (const _Tpw*) (wmap_base + iy1 * wmap_stride) + ix1 * src_channels;
    const float b00 = wy0 * wx0 * jac_det;
    const float b01 = wy0 * wx1 * jac_det;
    const float b10 = wy1 * wx0 * jac_det;
    const float b11 = wy1 * wx1 * jac_det;
    for( int c = 0; c < src_channels; ++c ) {
      const float w00 = b00 * m00[c];
      const float w01 = b01 * m01[c];
      const float w10 = b10 * m10[c];
      const float w11 = b11 * m11[c];
      const float wsm = (w00 + w01 + w10 + w11);
      cntrp[c] += wsm;
      accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
    }
  }
}

static ALWAYS_INLINE
cv::Vec2f compute_p(const int lx, const int gxmax,
    const int * const __restrict xtab_x0,
    const float * const __restrict xtab_wx0,
    const float * const __restrict xtab_wx1,
    const float * const __restrict xtab_wx2,
    const cv::Vec2f * __restrict rmp0,
    const cv::Vec2f * __restrict rmp1,
    const cv::Vec2f * __restrict rmp2,
    const float wy0,
    const float wy1,
    const float wy2)
{
  const int tx0 = xtab_x0[lx];
  const float twx0 = xtab_wx0[lx];
  const float twx1 = xtab_wx1[lx];
  const float twx2 = xtab_wx2[lx];

  const int x0 = std::max(0, std::min(tx0, gxmax));
  const int x1 = std::max(0, std::min(tx0 + 1, gxmax));
  const int x2 = std::max(0, std::min(tx0 + 2, gxmax));

  const cv::Vec2f q0 = rmp0[x0] * twx0 + rmp0[x1] * twx1 + rmp0[x2] * twx2;
  const cv::Vec2f q1 = rmp1[x0] * twx0 + rmp1[x1] * twx1 + rmp1[x2] * twx2;
  const cv::Vec2f q2 = rmp2[x0] * twx0 + rmp2[x1] * twx1 + rmp2[x2] * twx2;
  return q0 * wy0 + q1 * wy1 + q2 * wy2;
}


static ALWAYS_INLINE
void eval_bspline_row_center(int xbeg, int center_len,
    const int * const __restrict xtab_x0,
    const float * const __restrict xtab_wx0,
    const float * const __restrict xtab_wx1,
    const float * const __restrict xtab_wx2,
    const cv::Vec2f * const __restrict rmp0,
    const cv::Vec2f * const __restrict rmp1,
    const cv::Vec2f * const __restrict rmp2,
    float wy0, float wy1, float wy2,
    float * const __restrict px_buf,
    float * const __restrict py_buf,
    float * const __restrict jac_buf)
{
  for ( int i = 0; i < center_len; ++i ) {
    const int lx = xbeg + i;
    const int tx0 = xtab_x0[lx];

    const cv::Vec2f * const __restrict p0 = rmp0 + tx0;
    const cv::Vec2f * const __restrict p1 = rmp1 + tx0;
    const cv::Vec2f * const __restrict p2 = rmp2 + tx0;

    const float twx0 = xtab_wx0[lx];
    const float twx1 = xtab_wx1[lx];
    const float twx2 = xtab_wx2[lx];

    // Vertical B-spline contraction for the 3 columns
    const cv::Vec2f q0 = p0[0] * wy0 + p1[0] * wy1 + p2[0] * wy2;
    const cv::Vec2f q1 = p0[1] * wy0 + p1[1] * wy1 + p2[1] * wy2;
    const cv::Vec2f q2 = p0[2] * wy0 + p1[2] * wy1 + p2[2] * wy2;

    // Horizontal contraction for final point p
    const cv::Vec2f p = q0 * twx0 + q1 * twx1 + q2 * twx2;

    // Analytical derivatives (reusing q0, q2 and row differences)
    const cv::Vec2f d_gx = q2 - q0;
    const cv::Vec2f d_gy = (p2[0] - p0[0]) * twx0 + (p2[1] - p0[1]) * twx1 + (p2[2] - p0[2]) * twx2;

    px_buf[i] = p[0];
    py_buf[i] = p[1];
    jac_buf[i] = 0.25f * std::abs(d_gx[0] * d_gy[1] - d_gx[1] * d_gy[0]);
  }
}

} // namespace


template<class _Tp, class _Tpw, bool _PerChannelCounter, int src_channels>
static bool _rgb_drizzle_core(cv::InputArray _src_image, cv::InputArray weights,
    cv::InputOutputArray _acc,
    cv::InputOutputArray _cntr,
    cv::InputArray _rmap,
    float drop_size,
    float accScale, // ratio of acc pixel size / src pixel size
    const cv::Point & accTopLeft,
    const cv::Mat2f cuv[/*src.channels()*/])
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

  // const int src_channels = _src_image.channels();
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

  XTabsSoA xtabs;
  int raw_x_begin = 0, raw_x_end = dstSize.width;
  if ( rmap_base ) {
    generate_xtabs(grid_cols, dstSize.width, src_step, xtabs, raw_x_begin, raw_x_end);
  }

  // Offset of validRect inside dstRect (in scaled accumulator pixels)
  const int local_x0 = accValidRect.x - accTopLeft.x;
  const int local_x1 = local_x0 + accValidRect.width;
  const int x_begin = std::clamp(raw_x_begin, local_x0, local_x1);
  const int x_end = std::clamp(raw_x_end, local_x0, local_x1);
  const int * const __restrict xtab_x0 = xtabs.x0.data();
  const float * const __restrict xtab_wx0 = xtabs.wx0.data();
  const float * const __restrict xtab_wx1 = xtabs.wx1.data();
  const float * const __restrict xtab_wx2 = xtabs.wx2.data();

  parallel_for(accValidRect.y, accValidRect.y + accValidRect.height, [=](const auto & range) {

    const float half_drop = 0.5f * drop_size;
    const float half_src_step = 0.5f * src_step;
    const float offset_x = 0.5f * src_step - 0.5f;
    const float offset_y = 0.5f * src_step - 0.5f;
    const int xbeg = x_begin, xend = x_end;
    const int gxmax = grid_cols - 1, gymax = grid_rows - 1;
    const int cn = src_channels;
    const int cstep = _PerChannelCounter ? src_channels : 1;

    // Thread-local row buffers for vectorized B-spline evaluation (SoA)
    const int center_len = std::max(0, xend - xbeg);
    std::vector<float> buf_px(center_len);
    std::vector<float> buf_py(center_len);
    std::vector<float> buf_jac(center_len);
    float * const __restrict px_buf = buf_px.data();
    float * const __restrict py_buf = buf_py.data();
    float * const __restrict jac_buf = buf_jac.data();

    for ( int acc_y = rbegin(range); acc_y < rend(range); ++acc_y ) {
      const int ly = acc_y - accTopLeft.y;
      const float rmap_y = ly * src_step + offset_y;

      float * __restrict accp = (float *)(acc_base + acc_y * acc_stride) + accValidRect.x * cn;
      float * __restrict cntrp = (float *)(cntr_base + acc_y * cntr_stride) + accValidRect.x * cstep;

      if ( !rmap_base ) { // no remap
        for ( int lx = local_x0; lx < local_x1; ++lx, accp += cn, cntrp += cstep ) {
          const float rmap_x = lx * src_step + offset_x;
          accumulate_pixel<_Tp, _Tpw, _PerChannelCounter, src_channels>(rmap_x, rmap_y, 1.f,
              src_cols, src_rows,
              half_drop, half_src_step,
              src_base, src_stride,
              wmap_base, wmap_stride,
              accp, cntrp);
        }
      }
      else { // Quadratic B-spline interpolation on rmap grid
        const int yc = cvFloor(rmap_y + 0.5f);
        const float dy = rmap_y - yc; // [-0.5, 0.5]

        const int y0 = std::max(0, std::min(yc - 1, gymax));
        const int y1 = std::max(0, std::min(yc, gymax));
        const int y2 = std::max(0, std::min(yc + 1, gymax));

        const cv::Vec2f * __restrict rmp0 = (const cv::Vec2f *)(rmap_base + y0 * rmap_stride);
        const cv::Vec2f * __restrict rmp1 = (const cv::Vec2f *)(rmap_base + y1 * rmap_stride);
        const cv::Vec2f * __restrict rmp2 = (const cv::Vec2f *)(rmap_base + y2 * rmap_stride);

        const float wy0 = 0.5f * (0.5f - dy) * (0.5f - dy);
        const float wy1 = 0.75f - dy * dy;
        const float wy2 = 0.5f * (0.5f + dy) * (0.5f + dy);

        // Left edge with bounds checking
        for ( int lx = local_x0; lx < xbeg; ++lx, accp += cn, cntrp += cstep ) {

          const cv::Vec2f p = compute_p(lx, gxmax, xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2,
              rmp0, rmp1, rmp2, wy0, wy1, wy2);

          accumulate_pixel<_Tp, _Tpw, _PerChannelCounter, src_channels>(p[0], p[1], 1.f,
              src_cols, src_rows,
              half_drop, half_src_step,
              src_base, src_stride,
              wmap_base, wmap_stride,
              accp, cntrp);
        }

        // Pass 1 (Central zone): Vectorized B-spline + Jacobian evaluation into L1 buffers
        eval_bspline_row_center(xbeg, center_len,
            xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2,
            rmp0, rmp1, rmp2, wy0, wy1, wy2,
            px_buf, py_buf, jac_buf);

        // Pass 2 (Central zone): Pixel accumulation from L1 buffers
        for ( int i = 0; i < center_len; ++i, accp += cn, cntrp += cstep ) {
          accumulate_pixel<_Tp, _Tpw, _PerChannelCounter, src_channels>(
              px_buf[i], py_buf[i], jac_buf[i],
              src_cols, src_rows,
              half_drop, half_src_step,
              src_base, src_stride,
              wmap_base, wmap_stride,
              accp, cntrp);
        }

        // Right edge with bounds checking
        for ( int lx = xend; lx < local_x1; ++lx, accp += cn, cntrp += cstep ) {

          const cv::Vec2f p = compute_p(lx, gxmax, xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2,
              rmp0, rmp1, rmp2, wy0, wy1, wy2);

          accumulate_pixel<_Tp, _Tpw, _PerChannelCounter, src_channels>(p[0], p[1], 1.f,
              src_cols, src_rows,
              half_drop, half_src_step,
              src_base, src_stride,
              wmap_base, wmap_stride,
              accp, cntrp);
        }
      }
    }
  });

  return true;
}


template<class _Tp, class _Tpw, bool _PerChannelCounter>
static bool _rgb_drizzle_core_dispatch_channels(cv::InputArray src, cv::InputArray weights,
    cv::InputOutputArray acc,
    cv::InputOutputArray cntr,
    cv::InputArray rmap,
    float dropSize,
    float accScale, // ratio of acc pixel size / src pixel size
    const cv::Point & accTopLeft,
    const cv::Mat2f cuv[/*src.channels()*/])
{
  switch (src.channels()) {
    case 1: return _rgb_drizzle_core<_Tp, _Tpw, false, 1>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
    case 2: return _rgb_drizzle_core<_Tp, _Tpw, _PerChannelCounter, 2>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
    case 3: return _rgb_drizzle_core<_Tp, _Tpw, _PerChannelCounter, 3>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
    case 4: return _rgb_drizzle_core<_Tp, _Tpw, _PerChannelCounter, 4>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
  }

  return false;
}

template<class _Tp>
static bool _rgb_drizzle_dispatch_weights(cv::InputArray src, cv::InputArray weights,
    cv::InputOutputArray acc, cv::InputOutputArray cntr,
    cv::InputArray rmap,
    float dropSize,
    float accScale, // ratio of acc pixel size / src pixel size
    const cv::Point & accTopLeft,
    const cv::Mat2f cuv[/*src.channels()*/])
{
  const int src_channels = src.channels();
  const int cntr_channels = cntr.channels();

  if( weights.empty() ) {
    if( cntr_channels == 1 ) {
      return _rgb_drizzle_core_dispatch_channels<_Tp, void, false>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
    }
    if( cntr_channels == src_channels ) {
      return _rgb_drizzle_core_dispatch_channels<_Tp, void, true>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
    }
    CF_ERROR("Bad cntr channels: %d. Must be 1 or src_channels=%d", cntr_channels, src_channels);
    return false;
  }

  const int wmap_channels = weights.channels();
  if( wmap_channels == 1 && cntr_channels == 1 ) {
    switch (weights.type()) {
      case CV_8UC1:
        return _rgb_drizzle_core_dispatch_channels<_Tp, uint8_t, false>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
      case CV_32FC1:
        return _rgb_drizzle_core_dispatch_channels<_Tp, float, false>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
      default:
        break;
    }
  }
  else if( wmap_channels == src_channels && cntr_channels == src_channels ) {
    switch (weights.depth()) {
      case CV_8U:
        return _rgb_drizzle_core_dispatch_channels<_Tp, uint8_t, true>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
      case CV_32F:
        return _rgb_drizzle_core_dispatch_channels<_Tp, float, true>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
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
    const cv::Point & accTopLeft,
    const cv::Mat2f cuv[/*src.channels()*/])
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
      src, weights, acc, cntr, rmap, float(dropSize), float(accScale),
      accTopLeft, cuv);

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

