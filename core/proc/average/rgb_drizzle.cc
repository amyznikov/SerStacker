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

// Precompute pixel weights and the boundaries for Quadratic B-spline interpolation on rmap grid
struct XTabsSoA
{
  std::unique_ptr<int[]> ibuf;
  std::unique_ptr<float[]> fbuf;

  int * x0 = nullptr;
  float * wx0 = nullptr;
  float * wx1 = nullptr;
  float * wx2 = nullptr;

  void resize(size_t n)
  {
    const size_t stride = (n + 7) & ~size_t(7);
    ibuf = std::make_unique<int[]>(stride);
    fbuf = std::make_unique<float[]>(stride * 3);
    x0  = ibuf.get();
    wx0 = fbuf.get() + stride * 0;
    wx1 = fbuf.get() + stride * 1;
    wx2 = fbuf.get() + stride * 2;
  }
};

// Thread-local row buffers for vectorized B-spline evaluation
struct RowBuffers
{
  std::unique_ptr<float[]> fbuf;

  float * px = nullptr;
  float * py = nullptr;
  float * jac = nullptr;

  explicit RowBuffers(size_t n)
  {
    const size_t stride = (n + 7) & ~size_t(7);
    fbuf = std::make_unique<float[]>(stride * 3);
    px = fbuf.get() + stride * 0;
    py = fbuf.get() + stride * 1;
    jac    = fbuf.get() + stride * 2;
    std::fill_n(jac, n, 1.f);
  }
};

// Per-channel row buffers for vectorized B-spline evaluation
struct RowChannelBuffers
{
  std::unique_ptr<float[]> fbuf;
  std::unique_ptr<int[]> ibuf;

  float * ref_px = nullptr;
  float * ref_py = nullptr;
  float * jac    = nullptr;
  float * tmp_px = nullptr;
  float * tmp_py = nullptr;
  float * w00    = nullptr;
  float * w01    = nullptr;
  float * w10    = nullptr;
  float * w11    = nullptr;

  int * ix0 = nullptr;
  int * ix1 = nullptr;
  int * iy0 = nullptr;
  int * iy1 = nullptr;

  explicit RowChannelBuffers(size_t n)
  {
    const size_t stride = (n + 7) & ~size_t(7);
    fbuf = std::make_unique<float[]>(stride * 9);
    ibuf = std::make_unique<int[]>(stride * 4);

    ref_px = fbuf.get() + stride * 0;
    ref_py = fbuf.get() + stride * 1;
    jac    = fbuf.get() + stride * 2;
    tmp_px = fbuf.get() + stride * 3;
    tmp_py = fbuf.get() + stride * 4;
    w00    = fbuf.get() + stride * 5;
    w01    = fbuf.get() + stride * 6;
    w10    = fbuf.get() + stride * 7;
    w11    = fbuf.get() + stride * 8;

    ix0 = ibuf.get() + stride * 0;
    ix1 = ibuf.get() + stride * 1;
    iy0 = ibuf.get() + stride * 2;
    iy1 = ibuf.get() + stride * 3;

    std::fill_n(jac, n, 1.f);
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

  int * __restrict x0p = xtabs.x0;
  float * __restrict wx0p = xtabs.wx0;
  float * __restrict wx1p = xtabs.wx1;
  float * __restrict wx2p = xtabs.wx2;

  #pragma GCC ivdep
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
  const float in_bounds = float((px >= -0.5f) & (px <= src_cols - 0.5f) & (py >= -0.5f) & (py <= src_rows - 0.5f));

  const int tx = int(px);
  const int ty = int(py);
  const int sx0 = tx - int(float(tx) > px);
  const int sy0 = ty - int(float(ty) > py);
  const int sx1 = sx0 + 1;
  const int sy1 = sy0 + 1;
  const int ix0 = std::clamp(sx0, 0, src_cols - 1);
  const int iy0 = std::clamp(sy0, 0, src_rows - 1);
  const int ix1 = std::clamp(sx1, 0, src_cols - 1);
  const int iy1 = std::clamp(sy1, 0, src_rows - 1);

  const _Tp * const __restrict src0 = (const _Tp *)(src_base + iy0 * src_stride);
  const _Tp * const __restrict src1 = (const _Tp *)(src_base + iy1 * src_stride);
  const _Tp * const __restrict s00 = src0 + ix0 * src_channels;
  const _Tp * const __restrict s01 = src0 + ix1 * src_channels;
  const _Tp * const __restrict s10 = src1 + ix0 * src_channels;
  const _Tp * const __restrict s11 = src1 + ix1 * src_channels;

  const float ax0 = px - half_src_step, ax1 = px + half_src_step;
  const float ay0 = py - half_src_step, ay1 = py + half_src_step;

  const float wx0 = std::max(0.0f, std::min(ax1, sx0 + half_drop) - std::max(ax0, sx0 - half_drop));
  const float wx1 = std::max(0.0f, std::min(ax1, sx1 + half_drop) - std::max(ax0, sx1 - half_drop));
  const float wy0 = std::max(0.0f, std::min(ay1, sy0 + half_drop) - std::max(ay0, sy0 - half_drop));
  const float wy1 = std::max(0.0f, std::min(ay1, sy1 + half_drop) - std::max(ay0, sy1 - half_drop));

  const float scale_w = jac_det * in_bounds;
  const float b00 = wy0 * wx0 * scale_w;
  const float b01 = wy0 * wx1 * scale_w;
  const float b10 = wy1 * wx0 * scale_w;
  const float b11 = wy1 * wx1 * scale_w;

  if constexpr ( !has_input_weights ) {
    const float wsm = (b00 + b01 + b10 + b11);

    if constexpr ( !_PerChannelCounter ) {
      *cntrp += wsm;
    }
    else {
      #pragma GCC ivdep
      for ( int c = 0; c < src_channels; ++c ) {
        cntrp[c] += wsm;
      }
    }

    if constexpr ( src_channels != 3 ) {
      #pragma GCC ivdep
      for ( int c = 0; c < src_channels; ++c ) {
        accp[c] += (s00[c] * b00 + s01[c] * b01 + s10[c] * b10 + s11[c] * b11);
      }
    }
    else {
      const cv::v_float32x4 v00 = load_pixel_as_f32x4(s00);
      const cv::v_float32x4 v01 = load_pixel_as_f32x4(s01);
      const cv::v_float32x4 v10 = load_pixel_as_f32x4(s10);
      const cv::v_float32x4 v11 = load_pixel_as_f32x4(s11); // (float(s11[0]), float(s11[1]), float(s11[2]), 0.f);

      const float save3 = accp[3];
      cv::v_float32x4 v_acc = cv::vx_load(accp);
      v_acc = cv::v_fma(v00, cv::vx_setall_f32(b00), v_acc);
      v_acc = cv::v_fma(v01, cv::vx_setall_f32(b01), v_acc);
      v_acc = cv::v_fma(v10, cv::vx_setall_f32(b10), v_acc);
      v_acc = cv::v_fma(v11, cv::vx_setall_f32(b11), v_acc);
      cv::v_store(accp, v_acc);
      accp[3] = save3;
    }
  }
  else if constexpr ( !_PerChannelCounter ) {
    const _Tpw * const __restrict wm0 = (const _Tpw *)(wmap_base + iy0 * wmap_stride);
    const _Tpw * const __restrict wm1 = (const _Tpw *)(wmap_base + iy1 * wmap_stride);

    const float w00 = b00 * wm0[ix0];
    const float w01 = b01 * wm0[ix1];
    const float w10 = b10 * wm1[ix0];
    const float w11 = b11 * wm1[ix1];
    *cntrp += (w00 + w01 + w10 + w11);

    if constexpr ( src_channels != 3 ) {
      #pragma GCC ivdep
      for ( int c = 0; c < src_channels; ++c ) {
        accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
      }
    }
    else {
      const cv::v_float32x4 v00 = load_pixel_as_f32x4(s00);
      const cv::v_float32x4 v01 = load_pixel_as_f32x4(s01);
      const cv::v_float32x4 v10 = load_pixel_as_f32x4(s10);
      const cv::v_float32x4 v11 = load_pixel_as_f32x4(s11); // (float(s11[0]), float(s11[1]), float(s11[2]), 0.f);

      const float save3 = accp[3];
      cv::v_float32x4 v_acc = cv::vx_load(accp);
      v_acc = cv::v_fma(v00, cv::vx_setall_f32(w00), v_acc);
      v_acc = cv::v_fma(v01, cv::vx_setall_f32(w01), v_acc);
      v_acc = cv::v_fma(v10, cv::vx_setall_f32(w10), v_acc);
      v_acc = cv::v_fma(v11, cv::vx_setall_f32(w11), v_acc);
      cv::v_store(accp, v_acc);
      accp[3] = save3;
    }
  }
  else {
    const _Tpw * const __restrict m00 = (const _Tpw *)(wmap_base + iy0 * wmap_stride) + ix0 * src_channels;
    const _Tpw * const __restrict m01 = (const _Tpw *)(wmap_base + iy0 * wmap_stride) + ix1 * src_channels;
    const _Tpw * const __restrict m10 = (const _Tpw *)(wmap_base + iy1 * wmap_stride) + ix0 * src_channels;
    const _Tpw * const __restrict m11 = (const _Tpw *)(wmap_base + iy1 * wmap_stride) + ix1 * src_channels;

    if constexpr ( src_channels != 3 ) {
      #pragma GCC ivdep
      for ( int c = 0; c < src_channels; ++c ) {
        const float w00 = b00 * m00[c];
        const float w01 = b01 * m01[c];
        const float w10 = b10 * m10[c];
        const float w11 = b11 * m11[c];
        cntrp[c] += (w00 + w01 + w10 + w11);
        accp[c] += (s00[c] * w00 + s01[c] * w01 + s10[c] * w10 + s11[c] * w11);
      }
    }
    else {
      const cv::v_float32x4 w00 = cv::v_mul(cv::vx_setall_f32(b00), load_pixel_as_f32x4(m00));
      const cv::v_float32x4 w01 = cv::v_mul(cv::vx_setall_f32(b01), load_pixel_as_f32x4(m01));
      const cv::v_float32x4 w10 = cv::v_mul(cv::vx_setall_f32(b10), load_pixel_as_f32x4(m10));
      const cv::v_float32x4 w11 = cv::v_mul(cv::vx_setall_f32(b11), load_pixel_as_f32x4(m11));
      //const cv::v_float32x4 w11 = cv::v_mul(cv::vx_setall_f32(b11), cv::v_float32x4(float(m11[0]), float(m11[1]), float(m11[2]), 0.f));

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
      //v_acc = cv::v_fma(cv::v_float32x4(float(s11[0]), float(s11[1]), float(s11[2]), 0.f), w11, v_acc);
      cv::v_store(accp, v_acc);
      accp[3] = save_a3;
    }
  }
}

static ALWAYS_INLINE
cv::Vec2f eval_bspline_row_edge(const int lx, const int gxmax,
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
  #pragma GCC ivdep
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

static ALWAYS_INLINE void prepare_channel_row(int width,
    const float * const __restrict ref_px,
    const float * const __restrict ref_py,
    const float * const __restrict jac,
    const int src_cols, const int src_rows,
    const float half_drop, const float half_src_step,
    const uint8_t * const __restrict cuv_base, const size_t cuv_stride,
    RowChannelBuffers & buf)
{
  const int sxmax = src_cols - 1;
  const int symax = src_rows - 1;
  const float bxmin = -0.5f, bxmax = float(src_cols) - 0.5f;
  const float bymin = -0.5f, bymax = float(src_rows) - 0.5f;

  if ( cuv_base ) {
    float * const __restrict tpx = buf.tmp_px;
    float * const __restrict tpy = buf.tmp_py;
    #pragma GCC ivdep
    for ( int x = 0; x < width; ++x ) {
      const float rpx = ref_px[x];
      const float rpy = ref_py[x];
      const int lx = std::clamp(int(rpx + 0.5f), 0, sxmax);
      const int ly = std::clamp(int(rpy + 0.5f), 0, symax);
      const cv::Vec2f dc = ((const cv::Vec2f *)(cuv_base + ly * cuv_stride))[lx];
      tpx[x] = rpx + dc[0];
      tpy[x] = rpy + dc[1];
    }
  }

  const float * const __restrict px_src = cuv_base ? buf.tmp_px : ref_px;
  const float * const __restrict py_src = cuv_base ? buf.tmp_py : ref_py;

  int * const __restrict ix0p = buf.ix0;
  int * const __restrict ix1p = buf.ix1;
  int * const __restrict iy0p = buf.iy0;
  int * const __restrict iy1p = buf.iy1;
  float * const __restrict w00p = buf.w00;
  float * const __restrict w01p = buf.w01;
  float * const __restrict w10p = buf.w10;
  float * const __restrict w11p = buf.w11;

  #pragma GCC ivdep
  for ( int x = 0; x < width; ++x ) {
    const float px = px_src[x];
    const float py = py_src[x];

    const int tx = int(px);
    const int ty = int(py);
    const int sx0 = tx - int(float(tx) > px);
    const int sy0 = ty - int(float(ty) > py);

    ix0p[x] = std::clamp(sx0, 0, sxmax);
    ix1p[x] = std::clamp(sx0 + 1, 0, sxmax);
    iy0p[x] = std::clamp(sy0, 0, symax);
    iy1p[x] = std::clamp(sy0 + 1, 0, symax);

    const float fsx0 = float(sx0);
    const float fsy0 = float(sy0);
    const float fsx1 = fsx0 + 1.f;
    const float fsy1 = fsy0 + 1.f;

    const float jac2w = jac[x] * ((px >= bxmin) & (px <= bxmax) & (py >= bymin) & (py <= bymax));
    const float ax0 = px - half_src_step, ax1 = px + half_src_step;
    const float ay0 = py - half_src_step, ay1 = py + half_src_step;

    const float wx0 = std::max(0.0f, std::min(ax1, fsx0 + half_drop) - std::max(ax0, fsx0 - half_drop));
    const float wx1 = std::max(0.0f, std::min(ax1, fsx1 + half_drop) - std::max(ax0, fsx1 - half_drop));
    const float wy0 = std::max(0.0f, std::min(ay1, fsy0 + half_drop) - std::max(ay0, fsy0 - half_drop));
    const float wy1 = std::max(0.0f, std::min(ay1, fsy1 + half_drop) - std::max(ay0, fsy1 - half_drop));

    w00p[x] = wy0 * wx0 * jac2w;
    w01p[x] = wy0 * wx1 * jac2w;
    w10p[x] = wy1 * wx0 * jac2w;
    w11p[x] = wy1 * wx1 * jac2w;
  }
}

template<class _Tp, class _Tpw, int src_channels>
static ALWAYS_INLINE
void accumulate_channel_row(int c, int wmap_channels, int width, const RowChannelBuffers & buf,
    const uint8_t * const __restrict src_base, const size_t src_stride,
    const uint8_t * const __restrict wmap_base, const size_t wmap_stride,
    float * const __restrict accp,
    float * const __restrict cntrp)
{
  constexpr bool has_input_weights = !std::is_void_v<_Tpw>;

  const int * const __restrict ix0p = buf.ix0;
  const int * const __restrict ix1p = buf.ix1;
  const int * const __restrict iy0p = buf.iy0;
  const int * const __restrict iy1p = buf.iy1;
  const float * const __restrict w00p = buf.w00;
  const float * const __restrict w01p = buf.w01;
  const float * const __restrict w10p = buf.w10;
  const float * const __restrict w11p = buf.w11;

  if constexpr ( !has_input_weights ) {
    #pragma GCC ivdep
    for ( int x = 0; x < width; ++x ) {
      const int ix0 = ix0p[x], ix1 = ix1p[x];
      const int iy0 = iy0p[x], iy1 = iy1p[x];
      const _Tp * const __restrict src0 = (const _Tp *)(src_base + iy0 * src_stride) + c;
      const _Tp * const __restrict src1 = (const _Tp *)(src_base + iy1 * src_stride) + c;
      const float s00 = float(src0[ix0 * src_channels]), s01 = float(src0[ix1 * src_channels]);
      const float s10 = float(src1[ix0 * src_channels]), s11 = float(src1[ix1 * src_channels]);
      const float w00 = w00p[x], w01 = w01p[x];
      const float w10 = w10p[x], w11 = w11p[x];
      accp[x * src_channels + c] += (s00 * w00 + s01 * w01 + s10 * w10 + s11 * w11);
      cntrp[x * src_channels + c] += (w00 + w01 + w10 + w11);
    }
  }
  else if ( wmap_channels == 1 ) {
    #pragma GCC ivdep
    for ( int x = 0; x < width; ++x ) {
      const int ix0 = ix0p[x], ix1 = ix1p[x];
      const int iy0 = iy0p[x], iy1 = iy1p[x];

      const _Tp * const __restrict src0 = (const _Tp *)(src_base + iy0 * src_stride) + c;
      const _Tp * const __restrict src1 = (const _Tp *)(src_base + iy1 * src_stride) + c;
      const _Tpw * const __restrict wm0 = (const _Tpw *)(wmap_base + iy0 * wmap_stride);
      const _Tpw * const __restrict wm1 = (const _Tpw *)(wmap_base + iy1 * wmap_stride);

      const float s00 = src0[ix0 * src_channels], s01 = src0[ix1 * src_channels];
      const float s10 = src1[ix0 * src_channels], s11 = src1[ix1 * src_channels];
      const float w00 = w00p[x] * wm0[ix0], w01 = w01p[x] * wm0[ix1];
      const float w10 = w10p[x] * wm1[ix0], w11 = w11p[x] * wm1[ix1];

      accp[x * src_channels + c] += (s00 * w00 + s01 * w01 + s10 * w10 + s11 * w11);
      cntrp[x * src_channels + c] += (w00 + w01 + w10 + w11);
    }

  }
  else if ( wmap_channels == src_channels ) {
    #pragma GCC ivdep
    for ( int x = 0; x < width; ++x ) {
      const int ix0 = ix0p[x], ix1 = ix1p[x];
      const int iy0 = iy0p[x], iy1 = iy1p[x];

      const _Tp * const __restrict src0 = (const _Tp *)(src_base + iy0 * src_stride) + c;
      const _Tp * const __restrict src1 = (const _Tp *)(src_base + iy1 * src_stride) + c;
      const _Tpw * const __restrict wm0 = (const _Tpw *)(wmap_base + iy0 * wmap_stride) + c;
      const _Tpw * const __restrict wm1 = (const _Tpw *)(wmap_base + iy1 * wmap_stride) + c;

      const float s00 = src0[ix0 * src_channels], s01 = src0[ix1 * src_channels];
      const float s10 = src1[ix0 * src_channels], s11 = src1[ix1 * src_channels];
      const float w00 = w00p[x]* wm0[ix0 * src_channels], w01 = w01p[x]* wm0[ix1 * src_channels];
      const float w10 = w10p[x]* wm1[ix0 * src_channels], w11 = w11p[x]* wm1[ix1 * src_channels];

      accp[x * src_channels + c] += (s00 * w00 + s01 * w01 + s10 * w10 + s11 * w11);
      cntrp[x * src_channels + c] += (w00 + w01 + w10 + w11);
    }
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
  const int * const __restrict xtab_x0 = xtabs.x0;
  const float * const __restrict xtab_wx0 = xtabs.wx0;
  const float * const __restrict xtab_wx1 = xtabs.wx1;
  const float * const __restrict xtab_wx2 = xtabs.wx2;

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

    RowBuffers rbufs(center_len);
    float * const __restrict px = rbufs.px;
    float * const __restrict py = rbufs.py;
    float * const __restrict jac = rbufs.jac;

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

          const cv::Vec2f p = eval_bspline_row_edge(lx, gxmax, xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2,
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
            px, py, jac);

        // Pass 2 (Central zone): Pixel accumulation from L1 buffers
        for ( int i = 0; i < center_len; ++i, accp += cn, cntrp += cstep ) {
          accumulate_pixel<_Tp, _Tpw, _PerChannelCounter, src_channels>(
              px[i], py[i], jac[i],
              src_cols, src_rows,
              half_drop, half_src_step,
              src_base, src_stride,
              wmap_base, wmap_stride,
              accp, cntrp);
        }

        // Right edge with bounds checking
        for ( int lx = xend; lx < local_x1; ++lx, accp += cn, cntrp += cstep ) {

          const cv::Vec2f p = eval_bspline_row_edge(lx, gxmax, xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2,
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


template<class _Tp, class _Tpw, int src_channels>
static bool _rgb_drizzle_core_ca(cv::InputArray _src_image, cv::InputArray weights,
    cv::InputOutputArray _acc,
    cv::InputOutputArray _cntr,
    cv::InputArray _rmap,
    float drop_size,
    float accScale,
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
    return true;
  }

  const cv::Mat src = _src_image.getMat();
  const uint8_t * const __restrict src_base = src.ptr();
  const size_t src_stride = src.step;

  const cv::Mat wmap = has_weights ? weights.getMat() : cv::Mat();
  const int wmap_channels = has_weights ? weights.channels() : 1;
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

  const uint8_t * cuv_bases[src_channels] = { nullptr };
  size_t cuv_strides[src_channels] = { 0 };
  for ( int c = 0; c < src_channels; ++c ) {
    if ( !cuv[c].empty() ) {
      cuv_bases[c] = cuv[c].ptr();
      cuv_strides[c] = cuv[c].step;
    }
  }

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

  const int local_x0 = accValidRect.x - accTopLeft.x;
  const int local_x1 = local_x0 + accValidRect.width;
  const int row_width = accValidRect.width;
  const int x_begin = std::clamp(raw_x_begin, local_x0, local_x1);
  const int x_end = std::clamp(raw_x_end, local_x0, local_x1);
  const int * const __restrict xtab_x0 = xtabs.x0;
  const float * const __restrict xtab_wx0 = xtabs.wx0;
  const float * const __restrict xtab_wx1 = xtabs.wx1;
  const float * const __restrict xtab_wx2 = xtabs.wx2;

  parallel_for(accValidRect.y, accValidRect.y + accValidRect.height, [=](const auto & range) {

    const float half_drop = 0.5f * drop_size;
    const float half_src_step = 0.5f * src_step;
    const float offset_x = 0.5f * src_step - 0.5f;
    const float offset_y = 0.5f * src_step - 0.5f;
    const int xbeg = x_begin, xend = x_end;
    const int gxmax = grid_cols - 1, gymax = grid_rows - 1;
    constexpr int cn = src_channels;

    // Per-channel L1 buffers
    RowChannelBuffers ch_buf(row_width);
    float * const __restrict ref_px = ch_buf.ref_px;
    float * const __restrict ref_py = ch_buf.ref_py;
    float * const __restrict jac = ch_buf.jac;

    const int left_len = xbeg - local_x0;
    const int center_len = std::max(0, xend - xbeg);

    for ( int acc_y = rbegin(range); acc_y < rend(range); ++acc_y ) {
      const int ly = acc_y - accTopLeft.y;
      const float rmap_y = ly * src_step + offset_y;

      float * const __restrict accp = (float *)(acc_base + acc_y * acc_stride) + accValidRect.x * cn;
      float * const __restrict cntrp = (float *)(cntr_base + acc_y * cntr_stride) + accValidRect.x * cn;

      // Reference channel coordinates ref_px, ref_py, jac for current row
      if ( !rmap_base ) {
        for ( int i = 0; i < row_width; ++i ) {
          ref_px[i] = (local_x0 + i) * src_step + offset_x;
          ref_py[i] = rmap_y;
        }
      }
      else {
        const int yc = cvFloor(rmap_y + 0.5f);
        const float dy = rmap_y - yc;

        const int y0 = std::max(0, std::min(yc - 1, gymax));
        const int y1 = std::max(0, std::min(yc, gymax));
        const int y2 = std::max(0, std::min(yc + 1, gymax));

        const cv::Vec2f * __restrict rmp0 = (const cv::Vec2f *)(rmap_base + y0 * rmap_stride);
        const cv::Vec2f * __restrict rmp1 = (const cv::Vec2f *)(rmap_base + y1 * rmap_stride);
        const cv::Vec2f * __restrict rmp2 = (const cv::Vec2f *)(rmap_base + y2 * rmap_stride);

        const float wy0 = 0.5f * (0.5f - dy) * (0.5f - dy);
        const float wy1 = 0.75f - dy * dy;
        const float wy2 = 0.5f * (0.5f + dy) * (0.5f + dy);

        for ( int i = 0; i < left_len; ++i ) {
          const cv::Vec2f p = eval_bspline_row_edge(local_x0 + i, gxmax, xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2, rmp0, rmp1, rmp2, wy0, wy1, wy2);
          ref_px[i] = p[0];
          ref_py[i] = p[1];
        }

        eval_bspline_row_center(xbeg, center_len,
            xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2,
            rmp0, rmp1, rmp2, wy0, wy1, wy2,
            ref_px + left_len, ref_py + left_len, jac + left_len);

        for ( int lx = xend, i = left_len + center_len; lx < local_x1; ++lx, ++i ) {
          const cv::Vec2f p = eval_bspline_row_edge(lx, gxmax, xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2, rmp0, rmp1, rmp2, wy0, wy1, wy2);
          ref_px[i] = p[0];
          ref_py[i] = p[1];
        }
      }

      // Per-channel accumulation
      for ( int c = 0; c < cn; ++c ) {

        prepare_channel_row(row_width, ref_px, ref_py, jac,
            src_cols, src_rows, half_drop, half_src_step,
            cuv_bases[c], cuv_strides[c], ch_buf);

        accumulate_channel_row<_Tp, _Tpw, cn>(c, wmap_channels, row_width,
            ch_buf, src_base, src_stride, wmap_base, wmap_stride,
            accp, cntrp);
      }
    }
  });

  return true;
}

template<class _Tp, class _Tpw>
static bool _rgb_drizzle_dispatch_channels(cv::InputArray src, cv::InputArray weights,
    cv::InputOutputArray acc,
    cv::InputOutputArray cntr,
    cv::InputArray rmap,
    float dropSize,
    float accScale,
    const cv::Point & accTopLeft,
    const cv::Mat2f cuv[])
{
  const int src_channels = src.channels();

  if( cuv ) {
    switch (src_channels) {
      case 1: return _rgb_drizzle_core_ca<_Tp, _Tpw, 1>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
      case 2: return _rgb_drizzle_core_ca<_Tp, _Tpw, 2>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
      case 3: return _rgb_drizzle_core_ca<_Tp, _Tpw, 3>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
      case 4: return _rgb_drizzle_core_ca<_Tp, _Tpw, 4>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft, cuv);
    }
  }
  else if( cntr.channels() == 1 ) {
    switch (src_channels) {
      case 1: return _rgb_drizzle_core<_Tp, _Tpw, false, 1>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft);
      case 2: return _rgb_drizzle_core<_Tp, _Tpw, false, 2>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft);
      case 3: return _rgb_drizzle_core<_Tp, _Tpw, false, 3>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft);
      case 4: return _rgb_drizzle_core<_Tp, _Tpw, false, 4>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft);
    }
  }
  else {
    switch (src_channels) {
      case 1: return _rgb_drizzle_core<_Tp, _Tpw, true, 1>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft);
      case 2: return _rgb_drizzle_core<_Tp, _Tpw, true, 2>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft);
      case 3: return _rgb_drizzle_core<_Tp, _Tpw, true, 3>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft);
      case 4: return _rgb_drizzle_core<_Tp, _Tpw, true, 4>(src, weights, acc, cntr, rmap, dropSize, accScale, accTopLeft);
    }
  }

  return false;
}

template<class _Tp>
static bool _rgb_drizzle_dispatch_weights(cv::InputArray src, cv::InputArray weights,
    cv::InputOutputArray acc, cv::InputOutputArray cntr,
    cv::InputArray rmap,
    float dropSize,
    float accScale,
    const cv::Point & accTopLeft,
    const cv::Mat2f cuv[])
{
  if ( weights.empty() ) {
    return _rgb_drizzle_dispatch_channels<_Tp, void>(src, weights, acc, cntr, rmap,
        dropSize, accScale, accTopLeft, cuv);
  }
  switch ( weights.depth() ) {
    case CV_8U:
      return _rgb_drizzle_dispatch_channels<_Tp, uint8_t>(src, weights, acc, cntr, rmap,
          dropSize, accScale, accTopLeft, cuv);
    case CV_32F:
      return _rgb_drizzle_dispatch_channels<_Tp, float>(src, weights, acc, cntr, rmap,
          dropSize, accScale, accTopLeft, cuv);
  }
  return false;
}

static bool validate_rgb_drizzle_inputs(cv::InputArray src, cv::InputArray weights,
    cv::InputArray acc, cv::InputArray cntr, cv::InputArray rmap,
    double accScale, const cv::Mat2f cuv[], bool & have_cuv)
{
  have_cuv = false;

  if ( src.empty() ) {
    CF_ERROR("src is empty");
    return false;
  }

  const int src_channels = src.channels();
  if ( src_channels < 1 || src_channels > 4 ) {
    CF_ERROR("Unsupported src.channels=%d (expected 1..4)", src_channels);
    return false;
  }

  if ( accScale < 1.0 ) {
    CF_ERROR("Downscaling is not supported in 2x2 drizzle (accScale=%f < 1.0)", accScale);
    return false;
  }

  if ( !rmap.empty() && rmap.type() != CV_32FC2 ) {
    CF_ERROR("Bad rmap type=%d (expected CV_32FC2)", rmap.type());
    return false;
  }

  if ( acc.empty() || cntr.empty() || acc.size() != cntr.size() ) {
    CF_ERROR("Invalid or mismatched acc (%dx%d) and cntr (%dx%d) sizes",
        acc.cols(), acc.rows(), cntr.cols(), cntr.rows());
    return false;
  }

  if ( acc.type() != CV_MAKETYPE(CV_32F, src_channels) ) {
    CF_ERROR("Bad acc type=%d for src.channels=%d (expected CV_32FC%d)",
        acc.type(), src_channels, src_channels);
    return false;
  }

  const int cntr_channels = cntr.channels();
  if ( cntr.depth() != CV_32F || (cntr_channels != 1 && cntr_channels != src_channels) ) {
    CF_ERROR("Bad cntr type=%d for src.channels=%d (expected CV_32FC1 or CV_32FC%d)",
        cntr.type(), src_channels, src_channels);
    return false;
  }

  const cv::Size src_size = src.size();

  if ( cuv ) {
    for ( int c = 0; c < src_channels; ++c ) {
      if ( !cuv[c].empty() ) {
        if ( cuv[c].type() != CV_32FC2 || cuv[c].size() != src_size ) {
          CF_ERROR("Bad cuv[c=%d]: type=%d size=%dx%d (expected CV_32FC2 %dx%d)",
              c, cuv[c].type(), cuv[c].cols, cuv[c].rows, src_size.width, src_size.height);
          return false;
        }
        have_cuv = true;
      }
    }
  }

  if ( have_cuv ) {
    if ( cntr_channels != src_channels ) {
      CF_ERROR("Bad cntr_channels=%d when cuv is used (expected src_channels=%d)",
          cntr_channels, src_channels);
      return false;
    }
    if ( !weights.empty() ) {
      const int wmap_channels = weights.channels();
      if ( weights.size() != src_size ||
           (weights.depth() != CV_8U && weights.depth() != CV_32F) ||
           (wmap_channels != 1 && wmap_channels != src_channels) ) {
        CF_ERROR("Bad weights: size=%dx%d type=%d (expected %dx%d CV_8U/CV_32F with 1 or %d channels)",
            weights.cols(), weights.rows(), weights.type(),
            src_size.width, src_size.height, src_channels);
        return false;
      }
    }
  }
  else {
    if ( !weights.empty() ) {
      const int wmap_channels = weights.channels();
      if ( weights.size() != src_size ||
           (weights.depth() != CV_8U && weights.depth() != CV_32F) ||
           wmap_channels != cntr_channels ) {
        CF_ERROR("Bad weights: size=%dx%d type=%d (expected %dx%d CV_8U/CV_32F with %d channels)",
            weights.cols(), weights.rows(), weights.type(),
            src_size.width, src_size.height, cntr_channels);
        return false;
      }
    }
  }

  return true;
}

bool rgb_drizzle_accumulate(cv::InputArray src, cv::InputArray weights,
    cv::InputOutputArray acc, cv::InputOutputArray cntr,
    cv::InputArray rmap,
    double dropSize,
    double accScale,
    const cv::Point & accTopLeft,
    const cv::Mat2f cuv[/*src.channels()*/])
{
  INSTRUMENT_REGION("");

  bool have_cuv = false;
  if ( !validate_rgb_drizzle_inputs(src, weights, acc, cntr, rmap, accScale, cuv, have_cuv) ) {
    return false;
  }

  CV_DISPATCH(src.depth(), _rgb_drizzle_dispatch_weights,
      src, weights, acc, cntr, rmap, float(dropSize), float(accScale),
      accTopLeft, have_cuv ? cuv : nullptr);

  CF_ERROR("APP BUG: BAD srcImage.depth()=%d", src.depth());
  return false;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////

template<class _Tp, class _Tpm>
static bool _rgb_drizzle_compute_core(cv::InputArray _acc, cv::InputArray _cntr,
    cv::OutputArray avg, cv::OutputArray mask, float scale)
{
  constexpr bool need_avg = !std::is_void_v<_Tp>;
  constexpr bool need_mask = !std::is_void_v<_Tpm>;
  constexpr float eps = 1e-12f;

  static_assert(!need_mask || std::is_same_v<_Tpm, uint8_t> || std::is_same_v<_Tpm, float>,
      "Unsupported mask type: only uint8_t and float are supported");

  if constexpr ( !need_avg && !need_mask ) {
    return true;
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

        const float * __restrict cntrp = (const float *)(cntr_base + y * cntr_stride);
        const float * __restrict accp = (const float *)(acc_base + y * acc_stride);

        if constexpr ( need_avg ) {
          _Tp * __restrict avgp = (_Tp *)(avg_base + y * avg_stride);
          if ( acc_channels == cntr_channels ) {
            const int xmax = size.width * acc_channels;
            #pragma GCC ivdep
            for ( int x = 0; x < xmax; ++x ) {
              const float w = scale / std::max(eps, cntrp[x]);
              avgp[x] = cv::saturate_cast<_Tp>(accp[x] * w);
            }
          }
          else {
            const int xmax = size.width;
            #pragma GCC ivdep
            for ( int x = 0; x < xmax; ++x, accp += acc_channels, avgp += acc_channels ) {
              const float w = scale / std::max(eps, cntrp[x]);
              for ( int c = 0; c < acc_channels; ++c ) {
                avgp[c] = cv::saturate_cast<_Tp>(accp[c] * w);
              }
            }
          }
        }

        if constexpr ( need_mask ) {
          _Tpm * __restrict mskp = (_Tpm *)(msk_base + y * msk_stride);
          const int xmax = size.width;
          if ( cntr_channels == 1 ) {
            #pragma GCC ivdep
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
            #pragma GCC ivdep
            for ( int x = 0; x < xmax; ++x, cntrp += cntr_channels ) {
              float w = cntrp[0];
              for ( int c = 1; c < cntr_channels; ++c ) {
                w = std::min(w, cntrp[c]);
              }
              if constexpr ( std::is_same_v<_Tpm, uint8_t> ) {
                mskp[x] = w > eps ? 255 : 0;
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

  return true;
}

template<class _Tp>
static bool _rgb_drizzle_dispatch_mask(cv::InputArray acc, cv::InputArray cntr,
    cv::OutputArray avg, cv::OutputArray mask, float scale, int mdepth)
{
  if( !mask.needed() ) {
    if constexpr ( !std::is_void_v<_Tp> ) {
      return _rgb_drizzle_compute_core<_Tp, void>(acc, cntr, avg, mask, scale);
    }
    return true;
  }

  switch (mdepth) {
    case CV_8U: return _rgb_drizzle_compute_core<_Tp, uint8_t>(acc, cntr, avg, mask, scale);
    case CV_32F:return _rgb_drizzle_compute_core<_Tp, float>(acc, cntr, avg, mask, scale);
  }

  CF_ERROR("Invalid mask depth=%d in rgb_drizzle_compute (expected CV_8U or CV_32F)", mdepth);
  return false;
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

