/*
 * cfa_drizzle.cc
 *
 *  Created on: Nov 30, 2026
 *      Author: amyznikov
 */
#include "cfa_drizzle.h"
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
struct CFA_RowBuffers
{
  std::unique_ptr<float[]> fbuf;

  float * px = nullptr;
  float * py = nullptr;
  float * jac = nullptr;

  explicit CFA_RowBuffers(size_t n)
  {
    const size_t stride = (n + 7) & ~size_t(7);
    fbuf = std::make_unique<float[]>(stride * 3);

    px = fbuf.get() + stride * 0;
    py = fbuf.get() + stride * 1;
    jac    = fbuf.get() + stride * 2;
    std::fill_n(jac, n, 1.f);
  }
};

// Thread-local channel row buffers for vectorized B-spline evaluation
struct CFA_RowChannelBuffers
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

  explicit CFA_RowChannelBuffers(size_t n)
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

  for( int x = 0; x < dst_width; ++x ) {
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

static ALWAYS_INLINE
void prepare_cfa_channel_row(int width, int c,
    const float * const __restrict ref_px,
    const float * const __restrict ref_py,
    const float * const __restrict jac,
    const int cfa_cols, const int cfa_rows,
    const float half_drop, const float half_src_step,
    const int cfa_lut[2][2],
    const uint8_t * const __restrict cuv_base, const size_t cuv_stride,
    CFA_RowChannelBuffers & buf)
{
  const int sxmax = cfa_cols - 1;
  const int symax = cfa_rows - 1;
  const float bxmin = -0.5f, bxmax = float(cfa_cols) - 0.5f;
  const float bymin = -0.5f, bymax = float(cfa_rows) - 0.5f;

  const uint32_t phase_mask =
      (uint32_t(cfa_lut[0][0] == c) << 0) |
      (uint32_t(cfa_lut[0][1] == c) << 1) |
      (uint32_t(cfa_lut[1][0] == c) << 2) |
      (uint32_t(cfa_lut[1][1] == c) << 3);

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
    const int sx1 = sx0 + 1;
    const int sy1 = sy0 + 1;

    ix0p[x] = std::clamp(sx0, 0, sxmax);
    ix1p[x] = std::clamp(sx1, 0, sxmax);
    iy0p[x] = std::clamp(sy0, 0, symax);
    iy1p[x] = std::clamp(sy1, 0, symax);

    const float m00 = float((phase_mask >> (((sy0 & 1) << 1) | (sx0 & 1))) & 1u);
    const float m01 = float((phase_mask >> (((sy0 & 1) << 1) | (sx1 & 1))) & 1u);
    const float m10 = float((phase_mask >> (((sy1 & 1) << 1) | (sx0 & 1))) & 1u);
    const float m11 = float((phase_mask >> (((sy1 & 1) << 1) | (sx1 & 1))) & 1u);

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

    w00p[x] = wy0 * wx0 * jac2w * m00;
    w01p[x] = wy0 * wx1 * jac2w * m01;
    w10p[x] = wy1 * wx0 * jac2w * m10;
    w11p[x] = wy1 * wx1 * jac2w * m11;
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

  const cv::Vec2f v0 = rmp0[x0] * twx0 + rmp0[x1] * twx1 + rmp0[x2] * twx2;
  const cv::Vec2f v1 = rmp1[x0] * twx0 + rmp1[x1] * twx1 + rmp1[x2] * twx2;
  const cv::Vec2f v2 = rmp2[x0] * twx0 + rmp2[x1] * twx1 + rmp2[x2] * twx2;
  return v0 * wy0 + v1 * wy1 + v2 * wy2;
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
    const float twx0 = xtab_wx0[lx];
    const float twx1 = xtab_wx1[lx];
    const float twx2 = xtab_wx2[lx];

    const cv::Vec2f * __restrict p0 = rmp0 + tx0;
    const cv::Vec2f * __restrict p1 = rmp1 + tx0;
    const cv::Vec2f * __restrict p2 = rmp2 + tx0;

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


template<class _Tp, class _Tpw>
static ALWAYS_INLINE
void accumulate_cfa_pixel(float px, float py, const float jac_det,
    const int cfa_cols, const int cfa_rows,
    const float half_drop, const float half_src_step,
    const uint8_t * __restrict cfa_base, const size_t cfa_stride,
    const uint8_t * __restrict wmap_base, const size_t wmap_stride,
    const int cfa_lut[2][2],
    cv::Vec3f & accp, cv::Vec3f & cntrp)
{
  constexpr bool has_input_weights = !std::is_void_v<_Tpw>;

  // 2x2 neighborhood: sx0 <= px < sx1, sy0 <= py < sy1
  const int sx0 = cvFloor(px), sy0 = cvFloor(py);
  const int sx1 = sx0 + 1, sy1 = sy0 + 1;

  // acc footprint boundaries in CFA coordinates
  const float ax0 = px - half_src_step, ax1 = px + half_src_step;
  const float ay0 = py - half_src_step, ay1 = py + half_src_step;

  const int c00 = cfa_lut[sy0 & 1][sx0 & 1];
  const int c01 = cfa_lut[sy0 & 1][sx1 & 1];
  const int c10 = cfa_lut[sy1 & 1][sx0 & 1];
  const int c11 = cfa_lut[sy1 & 1][sx1 & 1];

  // Fast-path: strictly inside CFA bounds (no std::clamp, in_bounds == 1.0f)
  // if( CV_LIKELY(sx0 >= 0 && sx0 < cfa_cols - 1 && sy0 >= 0 && sy0 < cfa_rows - 1) ) {
  if ( CV_LIKELY(unsigned(sx0) < unsigned(cfa_cols - 1) && unsigned(sy0) < unsigned(cfa_rows - 1)) ) {

    const _Tp * const __restrict src0 = (const _Tp*) (cfa_base + sy0 * cfa_stride);
    const _Tp * const __restrict src1 = (const _Tp*) (cfa_base + sy1 * cfa_stride);

    const float v00 = src0[sx0], v01 = src0[sx1];
    const float v10 = src1[sx0], v11 = src1[sx1];

    const float wx0 = std::max(0.0f, std::min(ax1, sx0 + half_drop) - std::max(ax0, sx0 - half_drop));
    const float wx1 = std::max(0.0f, std::min(ax1, sx1 + half_drop) - std::max(ax0, sx1 - half_drop));
    const float wy0 = std::max(0.0f, std::min(ay1, sy0 + half_drop) - std::max(ay0, sy0 - half_drop));
    const float wy1 = std::max(0.0f, std::min(ay1, sy1 + half_drop) - std::max(ay0, sy1 - half_drop));

    if constexpr ( !has_input_weights ) {
      const float w00 = wy0 * wx0 * jac_det;
      const float w01 = wy0 * wx1 * jac_det;
      const float w10 = wy1 * wx0 * jac_det;
      const float w11 = wy1 * wx1 * jac_det;

      accp[c00] += v00 * w00; cntrp[c00] += w00;
      accp[c01] += v01 * w01; cntrp[c01] += w01;
      accp[c10] += v10 * w10; cntrp[c10] += w10;
      accp[c11] += v11 * w11; cntrp[c11] += w11;
    }
    else {
      const _Tpw * const __restrict wm0 = (const _Tpw*) (wmap_base + sy0 * wmap_stride);
      const _Tpw * const __restrict wm1 = (const _Tpw*) (wmap_base + sy1 * wmap_stride);
      const float w00 = wy0 * wx0 * wm0[sx0] * jac_det;
      const float w01 = wy0 * wx1 * wm0[sx1] * jac_det;
      const float w10 = wy1 * wx0 * wm1[sx0] * jac_det;
      const float w11 = wy1 * wx1 * wm1[sx1] * jac_det;

      accp[c00] += v00 * w00; cntrp[c00] += w00;
      accp[c01] += v01 * w01; cntrp[c01] += w01;
      accp[c10] += v10 * w10; cntrp[c10] += w10;
      accp[c11] += v11 * w11; cntrp[c11] += w11;
    }

    return;
  }

  // Fallback for image boundary pixels
  const float in_bounds = float((px >= -0.5f) & (px <= cfa_cols - 0.5f) & (py >= -0.5f) & (py <= cfa_rows - 0.5f));

  const int ix0 = std::clamp(sx0, 0, cfa_cols - 1);
  const int iy0 = std::clamp(sy0, 0, cfa_rows - 1);
  const int ix1 = std::clamp(sx1, 0, cfa_cols - 1);
  const int iy1 = std::clamp(sy1, 0, cfa_rows - 1);

  const _Tp * const __restrict src0 = (const _Tp*) (cfa_base + iy0 * cfa_stride);
  const _Tp * const __restrict src1 = (const _Tp*) (cfa_base + iy1 * cfa_stride);

  const float v00 = src0[ix0], v01 = src0[ix1];
  const float v10 = src1[ix0], v11 = src1[ix1];

  const float wx0 = in_bounds * std::max(0.0f, std::min(ax1, sx0 + half_drop) - std::max(ax0, sx0 - half_drop));
  const float wx1 = in_bounds * std::max(0.0f, std::min(ax1, sx1 + half_drop) - std::max(ax0, sx1 - half_drop));
  const float wy0 = in_bounds * std::max(0.0f, std::min(ay1, sy0 + half_drop) - std::max(ay0, sy0 - half_drop));
  const float wy1 = in_bounds * std::max(0.0f, std::min(ay1, sy1 + half_drop) - std::max(ay0, sy1 - half_drop));

  if constexpr ( !has_input_weights ) {
    const float w00 = wy0 * wx0 * jac_det;
    const float w01 = wy0 * wx1 * jac_det;
    const float w10 = wy1 * wx0 * jac_det;
    const float w11 = wy1 * wx1 * jac_det;

    accp[c00] += v00 * w00;  cntrp[c00] += w00;
    accp[c01] += v01 * w01;  cntrp[c01] += w01;
    accp[c10] += v10 * w10;  cntrp[c10] += w10;
    accp[c11] += v11 * w11;  cntrp[c11] += w11;
  }
  else {
    const _Tpw * const __restrict wm0 = (const _Tpw*) (wmap_base + iy0 * wmap_stride);
    const _Tpw * const __restrict wm1 = (const _Tpw*) (wmap_base + iy1 * wmap_stride);
    const float w00 = wy0 * wx0 * wm0[ix0] * jac_det;
    const float w01 = wy0 * wx1 * wm0[ix1] * jac_det;
    const float w10 = wy1 * wx0 * wm1[ix0] * jac_det;
    const float w11 = wy1 * wx1 * wm1[ix1] * jac_det;

    accp[c00] += v00 * w00;  cntrp[c00] += w00;
    accp[c01] += v01 * w01;  cntrp[c01] += w01;
    accp[c10] += v10 * w10;  cntrp[c10] += w10;
    accp[c11] += v11 * w11;  cntrp[c11] += w11;
  }
}

template<class _Tp, class _Tpw>
static ALWAYS_INLINE
void accumulate_cfa_channel_row(int width, int c,
    const CFA_RowChannelBuffers & buf,
    const uint8_t * const __restrict cfa_base, const size_t cfa_stride,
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

#pragma GCC ivdep
  for ( int x = 0; x < width; ++x ) {
    const int ix0 = ix0p[x];
    const int ix1 = ix1p[x];
    const int iy0 = iy0p[x];
    const int iy1 = iy1p[x];

    const _Tp * const __restrict src0 = (const _Tp *)(cfa_base + iy0 * cfa_stride);
    const _Tp * const __restrict src1 = (const _Tp *)(cfa_base + iy1 * cfa_stride);

    const float v00 = float(src0[ix0]);
    const float v01 = float(src0[ix1]);
    const float v10 = float(src1[ix0]);
    const float v11 = float(src1[ix1]);

    float w00 = w00p[x];
    float w01 = w01p[x];
    float w10 = w10p[x];
    float w11 = w11p[x];

    if constexpr ( has_input_weights ) {
      const _Tpw * const __restrict wm0 = (const _Tpw *)(wmap_base + iy0 * wmap_stride);
      const _Tpw * const __restrict wm1 = (const _Tpw *)(wmap_base + iy1 * wmap_stride);
      w00 *= wm0[ix0];
      w01 *= wm0[ix1];
      w10 *= wm1[ix0];
      w11 *= wm1[ix1];
    }

    accp[x * 3 + c] += (v00 * w00 + v01 * w01 + v10 * w10 + v11 * w11);
    cntrp[x * 3 + c] += (w00 + w01 + w10 + w11);
  }
}

} // namespace

template<class _Tp, class _Tpw>
static bool _cfa_accumulate_core(cv::InputArray _cfa_image, cv::InputArray weights,
    cv::InputOutputArray _acc, cv::InputOutputArray _cntr,
    cv::InputArray _rmap,
    const int cfa_lookup[2][2],
    float dropSize,
    float accScale, // ratio of acc pixel size / src pixel size
    const cv::Point & accTopLeft)
{
  constexpr bool has_weights = !std::is_void_v<_Tpw>;

  if( _cfa_image.empty() || _cfa_image.channels() != 1 ) {
    CF_ERROR("Bad _cfa_image: empty or channels=%d (expected 1)", _cfa_image.channels());
    return false;
  }

  if( _acc.empty() || _cntr.empty() ) {
    CF_ERROR("Bad _acc or _cntr: not initialized");
    return false;
  }

  if( accScale < 1.0f ) {
    CF_ERROR("Downscaling is not supported in 2x2 CFA drizzle (accScale=%f < 1.0)", accScale);
    return false;
  }

  if constexpr ( has_weights ) {
    if( weights.size() != _cfa_image.size() || weights.channels() != 1 ) {
      CF_ERROR("Bad weights size (%dx%d) or channels (%d). Must be %dx%d, 1 channel",
          weights.cols(), weights.rows(), weights.channels(),
          _cfa_image.cols(), _cfa_image.rows());
      return false;
    }
  }

  // Grid size in 1:1 unscaled coordinates (defined by rmap if present, otherwise by cfa_image)
  const cv::Mat2f rmap = _rmap.empty() ? cv::Mat2f() : _rmap.getMat();
  const cv::Size gridSize = rmap.empty() ? _cfa_image.size() : rmap.size();
  const cv::Size dstSize(cvFloor(gridSize.width * accScale + 1e-4f),
      cvFloor(gridSize.height * accScale + 1e-4f));
  if( dstSize.width <= 0 || dstSize.height <= 0 ) {
    CF_ERROR("Invalid scaled dstSize (%dx%d)", dstSize.width, dstSize.height);
    return false;
  }

  const cv::Rect dstRect(accTopLeft.x, accTopLeft.y, dstSize.width, dstSize.height);
  const cv::Rect accRect(0, 0, _acc.cols(), _acc.rows());
  const cv::Rect validRect = dstRect & accRect;
  if( validRect.empty() ) {
    // Completely outside accumulator boundaries - nothing to accumulate
    return true;
  }

  const cv::Mat_<_Tp> cfa_image = _cfa_image.getMat();
  const uint8_t * const __restrict cfa_base = cfa_image.ptr();
  const size_t cfa_stride = cfa_image.step;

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

  const int cfa_rows = cfa_image.rows;
  const int cfa_cols = cfa_image.cols;
  const int grid_rows = gridSize.height;
  const int grid_cols = gridSize.width;
  const float src_step = 1.0f / accScale;

  // Quadratic B-spline interpolation tables over full dstSize, sliced to validRect
  XTabsSoA xtabs;
  int raw_x_begin = 0, raw_x_end = dstSize.width;
  if( rmap_base ) {
    generate_xtabs(grid_cols, dstSize.width, src_step, xtabs, raw_x_begin, raw_x_end);
  }

  // Offset of validRect inside dstRect (in scaled accumulator pixels)
  const int local_x0 = validRect.x - accTopLeft.x;
  const int local_x1 = local_x0 + validRect.width;
  const int x_begin = std::clamp(raw_x_begin, local_x0, local_x1);
  const int x_end = std::clamp(raw_x_end, local_x0, local_x1);

  const int * const __restrict xtab_x0 = xtabs.x0;
  const float * const __restrict xtab_wx0 = xtabs.wx0;
  const float * const __restrict xtab_wx1 = xtabs.wx1;
  const float * const __restrict xtab_wx2 = xtabs.wx2;

  parallel_for(validRect.y, validRect.y + validRect.height, [=](const auto & range) {

    const int cfa_lut[2][2] = {
      { cfa_lookup[0][0], cfa_lookup[0][1]},
      { cfa_lookup[1][0], cfa_lookup[1][1]}
    };

    const float half_drop = 0.5f * dropSize;
    const float half_src_step = 0.5f * src_step;
    const float offset_x = 0.5f * src_step - 0.5f;
    const float offset_y = 0.5f * src_step - 0.5f;
    const int xbeg = x_begin, xend = x_end;
    const int gxmax = grid_cols - 1, gymax = grid_rows - 1;

    // Thread-local row buffers for vectorized B-spline evaluation (SoA)
    const int center_len = std::max(0, xend - xbeg);

    CFA_RowBuffers rbufs(center_len);
    float * const __restrict px = rbufs.px;
    float * const __restrict py = rbufs.py;
    float * const __restrict jac = rbufs.jac;

    for ( int acc_y = rbegin(range); acc_y < rend(range); ++acc_y ) {
      const int ly = acc_y - accTopLeft.y;
      const float rmap_y = ly * src_step + offset_y;
      cv::Vec3f * __restrict accp = (cv::Vec3f *)(acc_base + acc_y * acc_stride) + validRect.x;
      cv::Vec3f * __restrict cntrp = (cv::Vec3f *)(cntr_base + acc_y * cntr_stride) + validRect.x;

      if ( !rmap_base ) { // no remap
        for ( int lx = local_x0; lx < local_x1; ++lx, ++accp, ++cntrp ) {
          const float rmap_x = lx * src_step + offset_x;
          accumulate_cfa_pixel<_Tp, _Tpw>(rmap_x, rmap_y, 1.f, cfa_cols, cfa_rows,
              half_drop, half_src_step,
              cfa_base, cfa_stride, wmap_base, wmap_stride,
              cfa_lut,
              *accp, *cntrp);
        }
      }
      else { // Quadratic B-spline interpolation on rmap grid
        const int yc = cvFloor(rmap_y + 0.5f);
        const float dy = rmap_y - yc;// [-0.5, 0.5]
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
        for ( int lx = local_x0; lx < xbeg; ++lx, ++accp, ++cntrp ) {
          const cv::Vec2f p = eval_bspline_row_edge(lx, gxmax, xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2,
              rmp0, rmp1, rmp2, wy0, wy1, wy2);

          accumulate_cfa_pixel<_Tp, _Tpw>(p[0], p[1], 1.f, cfa_cols, cfa_rows,
              half_drop, half_src_step,
              cfa_base, cfa_stride,
              wmap_base, wmap_stride,
              cfa_lut,
              *accp, *cntrp);
        }

        // Pass 1 (Central zone): Vectorized B-spline + Jacobian evaluation into L1 buffers
        eval_bspline_row_center(xbeg, center_len,
            xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2,
            rmp0, rmp1, rmp2, wy0, wy1, wy2,
            px, py, jac);

        // Pass 2 (Central zone): CFA pixel accumulation from L1 buffers
        for ( int i = 0; i < center_len; ++i, ++accp, ++cntrp ) {
          accumulate_cfa_pixel<_Tp, _Tpw>(px[i], py[i], jac[i],
              cfa_cols, cfa_rows, half_drop, half_src_step,
              cfa_base, cfa_stride, wmap_base, wmap_stride,
              cfa_lut, *accp, *cntrp);
        }

        // Right edge with bounds checking
        for ( int lx = xend; lx < local_x1; ++lx, ++accp, ++cntrp ) {
          const cv::Vec2f p = eval_bspline_row_edge(lx, gxmax, xtab_x0, xtab_wx0, xtab_wx1, xtab_wx2,
              rmp0, rmp1, rmp2, wy0, wy1, wy2);

          accumulate_cfa_pixel<_Tp, _Tpw>(p[0], p[1], 1.f, cfa_cols, cfa_rows,
              half_drop, half_src_step,
              cfa_base, cfa_stride,
              wmap_base, wmap_stride,
              cfa_lut,
              *accp, *cntrp);
        }
      }
    }
  });

  return true;
}


template<class _Tp, class _Tpw>
static bool _cfa_accumulate_ca_core(cv::InputArray _cfa_image, cv::InputArray weights,
    cv::InputOutputArray _acc, cv::InputOutputArray _cntr,
    cv::InputArray _rmap,
    const int cfa_lookup[2][2],
    float dropSize,
    float accScale,
    const cv::Point & accTopLeft,
    const cv::Mat2f cuv[3])
{
  constexpr bool has_weights = !std::is_void_v<_Tpw>;

  const cv::Mat2f rmap = _rmap.empty() ? cv::Mat2f() : _rmap.getMat();
  const cv::Size gridSize = rmap.empty() ? _cfa_image.size() : rmap.size();
  const cv::Size dstSize(cvFloor(gridSize.width * accScale + 1e-4f),
      cvFloor(gridSize.height * accScale + 1e-4f));
  if ( dstSize.width <= 0 || dstSize.height <= 0 ) {
    CF_ERROR("Invalid scaled dstSize (%dx%d)", dstSize.width, dstSize.height);
    return false;
  }

  const cv::Rect dstRect(accTopLeft.x, accTopLeft.y, dstSize.width, dstSize.height);
  const cv::Rect accRect(0, 0, _acc.cols(), _acc.rows());
  const cv::Rect validRect = dstRect & accRect;
  if ( validRect.empty() ) {
    return true;
  }

  const cv::Mat_<_Tp> cfa_image = _cfa_image.getMat();
  const uint8_t * const __restrict cfa_base = cfa_image.ptr();
  const size_t cfa_stride = cfa_image.step;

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

  const uint8_t * cuv_base_arr[3] = {
      cuv[0].empty() ? nullptr : cuv[0].ptr(),
      cuv[1].empty() ? nullptr : cuv[1].ptr(),
      cuv[2].empty() ? nullptr : cuv[2].ptr(),
  };
  const size_t cuv_stride_arr[3] = {
      cuv[0].step,
      cuv[1].step,
      cuv[2].step,
  };

  const int cfa_rows = cfa_image.rows;
  const int cfa_cols = cfa_image.cols;
  const int grid_rows = gridSize.height;
  const int grid_cols = gridSize.width;
  const float src_step = 1.0f / accScale;

  XTabsSoA xtabs;
  int raw_x_begin = 0, raw_x_end = dstSize.width;
  if ( rmap_base ) {
    generate_xtabs(grid_cols, dstSize.width, src_step, xtabs, raw_x_begin, raw_x_end);
  }

  const int local_x0 = validRect.x - accTopLeft.x;
  const int local_x1 = local_x0 + validRect.width;
  const int row_width = validRect.width;
  const int x_begin = std::clamp(raw_x_begin, local_x0, local_x1);
  const int x_end = std::clamp(raw_x_end, local_x0, local_x1);

  const int * const __restrict xtab_x0 = xtabs.x0;
  const float * const __restrict xtab_wx0 = xtabs.wx0;
  const float * const __restrict xtab_wx1 = xtabs.wx1;
  const float * const __restrict xtab_wx2 = xtabs.wx2;

  parallel_for(validRect.y, validRect.y + validRect.height, [=](const auto & range) {

    const int cfa_lut[2][2] = {
      { cfa_lookup[0][0], cfa_lookup[0][1] },
      { cfa_lookup[1][0], cfa_lookup[1][1] }
    };

    const float half_drop = 0.5f * dropSize;
    const float half_src_step = 0.5f * src_step;
    const float offset_x = 0.5f * src_step - 0.5f;
    const float offset_y = 0.5f * src_step - 0.5f;
    const int xbeg = x_begin, xend = x_end;
    const int gxmax = grid_cols - 1, gymax = grid_rows - 1;

    CFA_RowChannelBuffers ch_buf(row_width);
    float * const __restrict ref_px = ch_buf.ref_px;
    float * const __restrict ref_py = ch_buf.ref_py;
    float * const __restrict jac = ch_buf.jac;

    const int left_len = xbeg - local_x0;
    const int center_len = std::max(0, xend - xbeg);

    for ( int acc_y = rbegin(range); acc_y < rend(range); ++acc_y ) {
      const int ly = acc_y - accTopLeft.y;
      const float rmap_y = ly * src_step + offset_y;
      float * const __restrict accp = (float *)(acc_base + acc_y * acc_stride) + validRect.x * 3;
      float * const __restrict cntrp = (float *)(cntr_base + acc_y * cntr_stride) + validRect.x * 3;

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

      for ( int c = 0; c < 3; ++c ) {
        prepare_cfa_channel_row(row_width, c, ref_px, ref_py, jac,
            cfa_cols, cfa_rows, half_drop, half_src_step, cfa_lut,
            cuv_base_arr[c], cuv_stride_arr[c], ch_buf);

        accumulate_cfa_channel_row<_Tp, _Tpw>(row_width, c,
            ch_buf, cfa_base, cfa_stride, wmap_base, wmap_stride,
            accp, cntrp);
      }
    }
  });

  return true;
}

template<class _Tp>
static bool _cfa_accumulate_dispatch_weights(cv::InputArray cfa_image, cv::InputArray weights,
    cv::InputOutputArray _acc, cv::InputOutputArray _cntr,
    cv::InputArray rmap,
    const int cfa_lookup[2][2],
    float dropSize,
    float accScale, // ratio of acc pixel size / src pixel size
    const cv::Point & accTopLeft)
{
  if ( weights.empty() ) {
    return _cfa_accumulate_core<_Tp, void>(cfa_image, weights, _acc, _cntr, rmap, cfa_lookup,
        dropSize, accScale, accTopLeft);
  }

  if ( weights.size() != cfa_image.size() ) {
    CF_ERROR("Invalid weights size (%dx%d) for src size (%dx%d)", weights.cols(), weights.rows(),
        cfa_image.cols(), cfa_image.rows());
    return false;
  }

  switch ( weights.type() ) {
    case CV_8UC1:
      return _cfa_accumulate_core<_Tp, uint8_t>(cfa_image, weights, _acc, _cntr, rmap, cfa_lookup,
          dropSize, accScale, accTopLeft);
    case CV_32FC1:
      return _cfa_accumulate_core<_Tp, float>(cfa_image, weights, _acc, _cntr, rmap, cfa_lookup,
          dropSize, accScale, accTopLeft);
    default:
      break;
  }

  CF_ERROR("Not supported weights type=%d in cfa_accumulate (expected CV_8UC1 or CV_32FC1)", weights.type());
  return false;
}


template<class _Tp>
static bool _cfa_accumulate_ca_dispatch_weights(cv::InputArray cfa_image, cv::InputArray weights,
    cv::InputOutputArray _acc, cv::InputOutputArray _cntr,
    cv::InputArray rmap,
    const int cfa_lookup[2][2],
    float dropSize,
    float accScale,
    const cv::Point & accTopLeft,
    const cv::Mat2f cuv[3])
{
  if ( weights.empty() ) {
    return _cfa_accumulate_ca_core<_Tp, void>(cfa_image, weights, _acc, _cntr, rmap, cfa_lookup,
        dropSize, accScale, accTopLeft, cuv);
  }

  if ( weights.size() != cfa_image.size() || weights.channels() != 1 ) {
    CF_ERROR("Invalid weights size (%dx%d) or channels (%d) for cfa_image (%dx%d)",
        weights.cols(), weights.rows(), weights.channels(),
        cfa_image.cols(), cfa_image.rows());
    return false;
  }

  switch ( weights.type() ) {
    case CV_8UC1:
      return _cfa_accumulate_ca_core<_Tp, uint8_t>(cfa_image, weights, _acc, _cntr, rmap, cfa_lookup,
          dropSize, accScale, accTopLeft, cuv);
    case CV_32FC1:
      return _cfa_accumulate_ca_core<_Tp, float>(cfa_image, weights, _acc, _cntr, rmap, cfa_lookup,
          dropSize, accScale, accTopLeft, cuv);
    default:
      break;
  }

  CF_ERROR("Not supported weights type=%d in cfa_drizzle_accumulate (expected CV_8UC1 or CV_32FC1)", weights.type());
  return false;
}

bool cfa_drizzle_accumulate(cv::InputArray cfa_image, cv::InputArray weights,
    cv::InputOutputArray _acc, cv::InputOutputArray _cntr,
    cv::InputArray _rmap,
    const int cfa_lut[2][2],
    double dropSize,
    double accScale,
    const cv::Point & accTopleft,
    const cv::Mat2f cuv[3])
{
  INSTRUMENT_REGION("");

  if ( cfa_image.empty() || cfa_image.channels() != 1 ) {
    CF_ERROR("Expected non-empty single-channel raw bayer image, got channels=%d",
        cfa_image.channels());
    return false;
  }

  if ( _acc.empty() || _cntr.empty() || _acc.size() != _cntr.size() ) {
    CF_ERROR("Invalid or mismatched accumulator (%dx%d) and counter (%dx%d) sizes",
        _acc.cols(), _acc.rows(), _cntr.cols(), _cntr.rows());
    return false;
  }

  if ( _acc.type() != CV_32FC3 ) {
    CF_ERROR("Bad acc image type: must be CV_32FC3");
    return false;
  }

  if ( _cntr.type() != CV_32FC3 ) {
    CF_ERROR("Bad cntr image type: must be CV_32FC3");
    return false;
  }

  if ( !_rmap.empty() && _rmap.type() != CV_32FC2 ) {
    CF_ERROR("Bad rmap type=%d. Must be CV_32FC2", _rmap.type());
    return false;
  }

  if ( accScale < 1.0 ) {
    CF_ERROR("Downscaling is not supported in 2x2 CFA drizzle (accScale=%f < 1.0)", accScale);
    return false;
  }

  const cv::Size cfaSize = cfa_image.size();
  bool have_cuv = false;
  if ( cuv ) {
    for ( int c = 0; c < 3; ++c ) {
      if ( !cuv[c].empty() ) {
        have_cuv = true;
        if ( cuv[c].size() != cfaSize ) {
          CF_ERROR("uv[c=%d] size %dx%d must match cfa_image size %dx%d", c,
              cuv[c].cols, cuv[c].rows, cfaSize.width, cfaSize.height);
          return false;
        }
      }
    }
  }

  if ( !have_cuv ) {
    CV_DISPATCH(cfa_image.depth(), _cfa_accumulate_dispatch_weights,
        cfa_image, weights, _acc, _cntr, _rmap, cfa_lut,
        float(dropSize), float(accScale), accTopleft);
  }
  else {
    CV_DISPATCH(cfa_image.depth(), _cfa_accumulate_ca_dispatch_weights,
        cfa_image, weights, _acc, _cntr, _rmap, cfa_lut,
        float(dropSize), float(accScale), accTopleft, cuv);
  }

  CF_ERROR("APP BUG: BAD cfa_image.depth()=%d encountered in cfa_accumulate()", cfa_image.depth());
  return false;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////

template<class _Tp, class _Tpm, int _MaskChannels>
static void _cfa_drizzle_compute_core(const cv::Mat3f & acc, const cv::Mat3f & cntr,
    cv::OutputArray avg, cv::OutputArray mask, float scale)
{
  constexpr bool need_avg = !std::is_void_v<_Tp>;
  constexpr bool need_mask = !std::is_void_v<_Tpm>;
  constexpr float eps = 1e-5f;

  static_assert(!need_mask || std::is_same_v<_Tpm, uint8_t> || std::is_same_v<_Tpm, float>,
      "Unsupported mask type: only uint8_t and float are supported");
  static_assert(!need_mask || (_MaskChannels == 1 || _MaskChannels == 3),
      "Unsupported mask channels: only 1 and 3 are supported");

  if constexpr ( !need_avg && !need_mask ) {
    return;
  }
  else {
    const cv::Size size = acc.size();

    cv::Mat dst_avg;
    if constexpr ( need_avg ) {
      avg.create(size, CV_MAKETYPE(cv::DataType<_Tp>::depth, 3));
      dst_avg = avg.getMatRef();
    }

    cv::Mat dst_mask;
    if constexpr ( need_mask ) {
      mask.create(size, CV_MAKETYPE(cv::DataType<_Tpm>::depth, _MaskChannels));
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
        const cv::Vec3f * const accp = (const cv::Vec3f *)(acc_base + y * acc_stride);
        const cv::Vec3f * const cntrp = (const cv::Vec3f *)(cntr_base + y * cntr_stride);
        cv::Vec<_Tp, 3> * __restrict avgp = need_avg ? (cv::Vec<_Tp, 3> *)(avg_base + y * avg_stride) : nullptr;

        using MaskElem = std::conditional_t<_MaskChannels == 1, _Tpm, cv::Vec<_Tpm, 3>>;
        MaskElem * __restrict mskp = need_mask ? (MaskElem *)(msk_base + y * msk_stride) : nullptr;

        for ( int x = 0; x < size.width; ++x ) {
          const cv::Vec3f c = cntrp[x];

          if constexpr ( need_mask ) {
            if constexpr ( _MaskChannels == 1 ) {
              if constexpr ( std::is_same_v<_Tpm, uint8_t> ) {
                mskp[x] = (c[0] > 0.0f || c[1] > 0.0f || c[2] > 0.0f) ? 255 : 0;
              }
              else {
                mskp[x] = c[0] + c[1] + c[2];
              }
            }
            else { // _MaskChannels == 3
              if constexpr ( std::is_same_v<_Tpm, uint8_t> ) {
                mskp[x][0] = c[0] > 0.0f ? 255 : 0;
                mskp[x][1] = c[1] > 0.0f ? 255 : 0;
                mskp[x][2] = c[2] > 0.0f ? 255 : 0;
              }
              else {
                mskp[x] = c;
              }
            }
          }

          if constexpr ( need_avg ) {
            const cv::Vec3f a = accp[x];
            avgp[x][0] = cv::saturate_cast<_Tp>(c[0] > eps ? (a[0] * scale / c[0]) : 0.0f);
            avgp[x][1] = cv::saturate_cast<_Tp>(c[1] > eps ? (a[1] * scale / c[1]) : 0.0f);
            avgp[x][2] = cv::saturate_cast<_Tp>(c[2] > eps ? (a[2] * scale / c[2]) : 0.0f);
          }
        }
      }
    });
  }
}

template<class _Tp>
static bool _cfa_drizzle_dispatch_mask(const cv::Mat3f & acc, const cv::Mat3f & cntr,
    cv::OutputArray avg, cv::OutputArray mask, float scale, int mdepth, int mchannels)
{
  if ( !mask.needed() ) {
    if constexpr ( !std::is_void_v<_Tp> ) {
      _cfa_drizzle_compute_core<_Tp, void, 1>(acc, cntr, avg, mask, scale);
    }
    return true;
  }

  if ( mchannels == 1 ) {
    switch ( mdepth ) {
      case CV_8U:
        _cfa_drizzle_compute_core<_Tp, uint8_t, 1>(acc, cntr, avg, mask, scale);
        return true;
      case CV_32F:
        _cfa_drizzle_compute_core<_Tp, float, 1>(acc, cntr, avg, mask, scale);
        return true;
      default:
        break;
    }
  }
  else if ( mchannels == 3 ) {
    switch ( mdepth ) {
      case CV_8U:
        _cfa_drizzle_compute_core<_Tp, uint8_t, 3>(acc, cntr, avg, mask, scale);
        return true;
      case CV_32F:
        _cfa_drizzle_compute_core<_Tp, float, 3>(acc, cntr, avg, mask, scale);
        return true;
      default:
        break;
    }
  }

  CF_ERROR("Invalid mask depth=%d or channels=%d in cfa_drizzle_compute (expected CV_8U/CV_32F with 1 or 3 channels)",
      mdepth, mchannels);
  return false;
}

bool cfa_drizzle_compute(cv::InputArray _acc, cv::InputArray _cntr,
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

  if ( _acc.type() != CV_32FC3 ) {
    CF_ERROR("Bad acc image type: must be CV_32FC3");
    return false;
  }

  if ( _cntr.type() != CV_32FC3 ) {
    CF_ERROR("Bad cntr image type: must be CV_32FC3");
    return false;
  }

  int mdepth = CV_8U;
  int mchannels = 1;
  if ( need_mask ) {
    if ( mask.fixedType() ) {
      mdepth = mask.depth();
      mchannels = mask.channels();
    }
    if ( (mdepth != CV_8U && mdepth != CV_32F) || (mchannels != 1 && mchannels != 3) ) {
      CF_ERROR("Invalid mask depth=%d or channels=%d in cfa_drizzle_compute (expected CV_8U/CV_32F with 1 or 3 channels)",
          mdepth, mchannels);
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

  if ( avg.fixedType() ) {
    ddepth = avg.depth();
  }
  else if ( ddepth < 0 ) {
    ddepth = CV_32F;
  }

  const cv::Mat3f acc = _acc.getMat()(roi);
  const cv::Mat3f cntr = _cntr.getMat()(roi);

  if ( !need_avg ) {
    return _cfa_drizzle_dispatch_mask<void>(acc, cntr, avg, mask, float(dscale), mdepth, mchannels);
  }

  CV_DISPATCH(ddepth, _cfa_drizzle_dispatch_mask, acc, cntr, avg, mask, float(dscale), mdepth, mchannels);
  CF_ERROR("APP BUG: BAD ddepth=%d encountered in cfa_drizzle_compute", ddepth);

  return false;
}

