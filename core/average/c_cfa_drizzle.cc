/*
 * c_cfa_drizzle.cc
 *
 *  Created on: Nov 28, 2026
 *      Author: amyznikov
 */
#include "c_frame_accumulation.h"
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

namespace {

struct XTap {
  int x0;
  float wx0;
  float wx1;
  float wx2;
};

static void generate_xtabs(const cv::Size & srcSize, const cv::Size & dstSize, std::vector<XTap> & xtabs,
    int & out_x_begin, int & out_x_end)
{
  int x_begin = 0;
  int x_end = dstSize.width;

  const int max_x = srcSize.width - 1;
  const float scale_x = float(srcSize.width) / float(dstSize.width);

  xtabs.resize(dstSize.width);

  for ( int x = 0; x < dstSize.width; ++x ) {
    const float fx = (float(x) + 0.5f) * scale_x - 0.5f;
    const int xc = cvFloor(fx + 0.5f);
    const float dx = fx - xc; // [-0.5, 0.5]

    if ( xc - 1 < 0 ) {
      x_begin = x + 1;
    }
    if ( xc + 1 > max_x && x < x_end ) {
      x_end = x;
    }

    XTap & tap = xtabs[x];
    tap.x0 = xc - 1;
    tap.wx0 = 0.5f * (0.5f - dx) * (0.5f - dx);
    tap.wx1 = 0.75f - dx * dx;
    tap.wx2 = 0.5f * (0.5f + dx) * (0.5f + dx);
  }

  if ( x_begin > x_end ) {
    x_begin = x_end;
  }

  out_x_begin = x_begin;
  out_x_end = x_end;
}

template<class _Tp, class _Tpw>
static ALWAYS_INLINE
void accumualate_cfa_pixel(float px, float py,
    const int cfa_cols, const int cfa_rows,
    const float half_drop, const float half_acc_x, const float half_acc_y,
    const uint8_t * __restrict cfa_base, const size_t cfa_stride,
    const uint8_t * __restrict wmap_base, const size_t wmap_stride,
    const int cfa_lut[2][2],
    cv::Vec3f & accp, cv::Vec3f & cntrp)
{
  constexpr bool has_weights = !std::is_void_v<_Tpw>;

  const bool in_bounds = (px >= -0.5f) & (px <= cfa_cols - 0.5f) & (py >= -0.5f) & (py <= cfa_rows - 0.5f);
  const float valid_mask = in_bounds ? 1.0f : 0.0f;

  // 2x2 neighborhood: sx0 <= px < sx1, sy0 <= py < sy1
  const int sx0 = cvFloor(px), sy0 = cvFloor(py);
  const int sx1 = sx0 + 1, sy1 = sy0 + 1;

  // Safe read indices
  const int ix0 = std::clamp(sx0, 0, cfa_cols - 1);
  const int iy0 = std::clamp(sy0, 0, cfa_rows - 1);
  const int ix1 = std::clamp(sx1, 0, cfa_cols - 1);
  const int iy1 = std::clamp(sy1, 0, cfa_rows - 1);

  const _Tp * const __restrict src0 = (const _Tp *)(cfa_base + iy0 * cfa_stride);
  const _Tp * const __restrict src1 = (const _Tp *)(cfa_base + iy1 * cfa_stride);

  const float v00 = src0[ix0], v01 = src0[ix1];
  const float v10 = src1[ix0], v11 = src1[ix1];

  // acc footprint boundaries in CFA coordinates
  const float ax0 = px - half_acc_x, ax1 = px + half_acc_x;
  const float ay0 = py - half_acc_y, ay1 = py + half_acc_y;

  // 1D intersections for 2x2
  const float wx0 = std::max(0.0f, std::min(ax1, sx0 + half_drop) - std::max(ax0, sx0 - half_drop));
  const float wx1 = std::max(0.0f, std::min(ax1, sx1 + half_drop) - std::max(ax0, sx1 - half_drop));
  const float wy0 = std::max(0.0f, std::min(ay1, sy0 + half_drop) - std::max(ay0, sy0 - half_drop)) * valid_mask;
  const float wy1 = std::max(0.0f, std::min(ay1, sy1 + half_drop) - std::max(ay0, sy1 - half_drop)) * valid_mask;

  float w00 = wy0 * wx0;
  float w01 = wy0 * wx1;
  float w10 = wy1 * wx0;
  float w11 = wy1 * wx1;

  if constexpr ( has_weights ) {
    const _Tpw * const __restrict wm0 = (const _Tpw *)(wmap_base + iy0 * wmap_stride);
    const _Tpw * const __restrict wm1 = (const _Tpw *)(wmap_base + iy1 * wmap_stride);

    w00 *= wm0[ix0];
    w01 *= wm0[ix1];
    w10 *= wm1[ix0];
    w11 *= wm1[ix1];
  }

  const int c00 = cfa_lut[sy0 & 1][sx0 & 1];
  const int c01 = cfa_lut[sy0 & 1][sx1 & 1];
  const int c10 = cfa_lut[sy1 & 1][sx0 & 1];
  const int c11 = cfa_lut[sy1 & 1][sx1 & 1];

  accp[c00] += v00 * w00; cntrp[c00] += w00;
  accp[c01] += v01 * w01; cntrp[c01] += w01;
  accp[c10] += v10 * w10; cntrp[c10] += w10;
  accp[c11] += v11 * w11; cntrp[c11] += w11;
}

} // namespace

template<class _Tp, class _Tpw>
static bool _cfa_accumulate_core(cv::InputArray _cfa_image,
    cv::Mat3f & acc, cv::Mat3f & cntr,
    const cv::Mat2f & rmap,
    const int cfa_lookup[2][2],
    cv::InputArray weights)
{
  constexpr bool has_weights = !std::is_void_v<_Tpw>;

  if ( _cfa_image.empty() || _cfa_image.channels() != 1 ) {
    CF_ERROR("Bad _cfa_image: empty or channels=%d (expected 1)", _cfa_image.channels());
    return false;
  }

  if ( acc.empty() || cntr.empty() || acc.size() != cntr.size() ) {
    CF_ERROR("Invalid or mismatched accumulator (%dx%d) and counter (%dx%d) sizes",
        acc.cols, acc.rows, cntr.cols, cntr.rows);
    return false;
  }

  if ( !rmap.empty() && rmap.size() != _cfa_image.size() ) {
    CF_ERROR("Bad rmap size: %dx%d. Must be %dx%d", rmap.cols, rmap.rows,
        _cfa_image.cols(), _cfa_image.rows());
    return false;
  }

  if constexpr ( has_weights ) {
    if ( weights.size() != _cfa_image.size() || weights.channels() != 1 ) {
      CF_ERROR("Bad weights size (%dx%d) or channels (%d). Must be %dx%d, 1 channel",
          weights.cols(), weights.rows(), weights.channels(),
          _cfa_image.cols(), _cfa_image.rows());
      return false;
    }
  }

  const cv::Mat_<_Tp> cfa_image = _cfa_image.getMat();
  const uint8_t * const __restrict cfa_base = cfa_image.ptr();
  const size_t cfa_stride = cfa_image.step;

  const cv::Mat wmap = has_weights ? weights.getMat() : cv::Mat();
  const uint8_t * const __restrict wmap_base = has_weights ? wmap.ptr() : nullptr;
  const size_t wmap_stride = has_weights ? wmap.step : 0;

  uint8_t * const __restrict acc_base = acc.ptr();
  const size_t acc_stride = acc.step;

  uint8_t * const __restrict cntr_base = cntr.ptr();
  const size_t cntr_stride = cntr.step;

  const uint8_t * const __restrict rmap_base = rmap.empty() ? nullptr : rmap.ptr();
  const size_t rmap_stride = rmap.empty() ? 0 : rmap.step;

  const cv::Size srcSize = cfa_image.size();
  const cv::Size dstSize = acc.size();
  const int cfa_rows = cfa_image.rows;
  const int cfa_cols = cfa_image.cols;
  const int acc_rows = acc.rows;
  const int acc_cols = acc.cols;

  const float step_x = float(cfa_cols) / float(acc_cols);
  const float step_y = float(cfa_rows) / float(acc_rows);

  // Ensure 1 pixel of the sensor array covers no more than 2x2 pixels of the CFA
  if ( step_x > 1.0f || step_y > 1.0f ) {
    CF_ERROR("Downscaling is not supported in 2x2 CFA drizzle (step_x=%f, step_y=%f)", step_x, step_y);
    return false;
  }

  // Quadratic B-spline interpolation
  std::vector<XTap> xtabs;
  int x_begin = 0, x_end = dstSize.width;
  if ( rmap_base ) {
    generate_xtabs(srcSize, dstSize, xtabs, x_begin, x_end);
  }

  const XTap * const __restrict xtabs_ptr = xtabs.data();

  parallel_for(0, acc_rows, [=](const auto & range) {

    const int cfa_lut[2][2] = {
        { cfa_lookup[0][0], cfa_lookup[0][1] },
        { cfa_lookup[1][0], cfa_lookup[1][1] }
    };

    // Hardcoded pixfrac = 1 / scale = min(step_x, step_y)
    const float half_drop = 0.5f * std::min(step_x, step_y);
    const float half_acc_x = 0.5f * step_x;
    const float half_acc_y = 0.5f * step_y;
    const float offset_x = 0.5f * step_x - 0.5f;
    const float offset_y = 0.5f * step_y - 0.5f;
    const int xbeg = x_begin;
    const int xend = x_end;
    const int max_x = cfa_cols - 1;
    const int max_y = cfa_rows - 1;

    for ( int y = rbegin(range); y < rend(range); ++y ) {
      cv::Vec3f * __restrict accp = (cv::Vec3f *)(acc_base + y * acc_stride);
      cv::Vec3f * __restrict cntrp = (cv::Vec3f *)(cntr_base + y * cntr_stride);
      const float rmap_y = y * step_y + offset_y;

      if ( !rmap_base ) { // no remap
        for ( int x = 0; x < acc_cols; ++x ) {
          const float rmap_x = x * step_x + offset_x;
          accumualate_cfa_pixel<_Tp, _Tpw>(rmap_x, rmap_y, cfa_cols, cfa_rows,
              half_drop, half_acc_x, half_acc_y,
              cfa_base, cfa_stride,
              wmap_base, wmap_stride,
              cfa_lut,
              accp[x], cntrp[x]);
        }
      }
      else { // Quadratic B-spline interpolation
        const int yc = cvFloor(rmap_y + 0.5f);
        const float dy = rmap_y - yc; // [-0.5, 0.5]

        const int y0 = std::max(0, std::min(yc - 1, max_y));
        const int y1 = std::max(0, std::min(yc, max_y));
        const int y2 = std::max(0, std::min(yc + 1, max_y));

        const cv::Vec2f * __restrict rmp0 = (const cv::Vec2f *)(rmap_base + y0 * rmap_stride);
        const cv::Vec2f * __restrict rmp1 = (const cv::Vec2f *)(rmap_base + y1 * rmap_stride);
        const cv::Vec2f * __restrict rmp2 = (const cv::Vec2f *)(rmap_base + y2 * rmap_stride);

        const float wy0 = 0.5f * (0.5f - dy) * (0.5f - dy);
        const float wy1 = 0.75f - dy * dy;
        const float wy2 = 0.5f * (0.5f + dy) * (0.5f + dy);

        // Left edge with bounds checking
        for ( int x = 0; x < xbeg; ++x ) {
          const XTap & t = xtabs_ptr[x];
          const int x0 = std::max(0, std::min(t.x0, max_x));
          const int x1 = std::max(0, std::min(t.x0 + 1, max_x));
          const int x2 = std::max(0, std::min(t.x0 + 2, max_x));

          const cv::Vec2f v0 = rmp0[x0] * t.wx0 + rmp0[x1] * t.wx1 + rmp0[x2] * t.wx2;
          const cv::Vec2f v1 = rmp1[x0] * t.wx0 + rmp1[x1] * t.wx1 + rmp1[x2] * t.wx2;
          const cv::Vec2f v2 = rmp2[x0] * t.wx0 + rmp2[x1] * t.wx1 + rmp2[x2] * t.wx2;
          const cv::Vec2f p = v0 * wy0 + v1 * wy1 + v2 * wy2;

          accumualate_cfa_pixel<_Tp, _Tpw>(p[0], p[1], cfa_cols, cfa_rows,
              half_drop, half_acc_x, half_acc_y,
              cfa_base, cfa_stride,
              wmap_base, wmap_stride,
              cfa_lut,
              accp[x], cntrp[x]);
        }

        // Central zone with no branching, sequential memory access
        for ( int x = xbeg; x < xend; ++x ) {
          const XTap & t = xtabs_ptr[x];
          const cv::Vec2f * __restrict p0 = rmp0 + t.x0;
          const cv::Vec2f * __restrict p1 = rmp1 + t.x0;
          const cv::Vec2f * __restrict p2 = rmp2 + t.x0;

          const cv::Vec2f v0 = *(p0 + 0) * t.wx0 + *(p0 + 1) * t.wx1 + *(p0 + 2) * t.wx2;
          const cv::Vec2f v1 = *(p1 + 0) * t.wx0 + *(p1 + 1) * t.wx1 + *(p1 + 2) * t.wx2;
          const cv::Vec2f v2 = *(p2 + 0) * t.wx0 + *(p2 + 1) * t.wx1 + *(p2 + 2) * t.wx2;
          const cv::Vec2f p = v0 * wy0 + v1 * wy1 + v2 * wy2;

          accumualate_cfa_pixel<_Tp, _Tpw>(p[0], p[1], cfa_cols, cfa_rows,
              half_drop, half_acc_x, half_acc_y,
              cfa_base, cfa_stride,
              wmap_base, wmap_stride,
              cfa_lut,
              accp[x], cntrp[x]);
        }

        // Right edge with bounds checking
        for ( int x = xend; x < acc_cols; ++x ) {
          const XTap & t = xtabs_ptr[x];
          const int x0 = std::max(0, std::min(t.x0, max_x));
          const int x1 = std::max(0, std::min(t.x0 + 1, max_x));
          const int x2 = std::max(0, std::min(t.x0 + 2, max_x));

          const cv::Vec2f v0 = rmp0[x0] * t.wx0 + rmp0[x1] * t.wx1 + rmp0[x2] * t.wx2;
          const cv::Vec2f v1 = rmp1[x0] * t.wx0 + rmp1[x1] * t.wx1 + rmp1[x2] * t.wx2;
          const cv::Vec2f v2 = rmp2[x0] * t.wx0 + rmp2[x1] * t.wx1 + rmp2[x2] * t.wx2;
          const cv::Vec2f p = v0 * wy0 + v1 * wy1 + v2 * wy2;

          accumualate_cfa_pixel<_Tp, _Tpw>(p[0], p[1], cfa_cols, cfa_rows,
              half_drop, half_acc_x, half_acc_y,
              cfa_base, cfa_stride,
              wmap_base, wmap_stride,
              cfa_lut,
              accp[x], cntrp[x]);
        }
      }
    }
  });

  return true;
}

template<class _Tp>
static bool _cfa_accumulate_dispatch_weights(cv::InputArray cfa_image,
    cv::Mat3f & acc, cv::Mat3f & cntr,
    const cv::Mat2f & rmap,
    const int bayer_lookup[2][2],
    cv::InputArray weights)
{
  if ( weights.empty() ) {
    return _cfa_accumulate_core<_Tp, void>(cfa_image, acc, cntr, rmap, bayer_lookup, weights);
  }

  if ( weights.size() != cfa_image.size() ) {
    CF_ERROR("Invalid weights size (%dx%d) for src size (%dx%d)", weights.cols(), weights.rows(),
        cfa_image.cols(), cfa_image.rows());
    return false;
  }

  switch ( weights.type() ) {
    case CV_8UC1:
      return _cfa_accumulate_core<_Tp, uint8_t>(cfa_image, acc, cntr, rmap, bayer_lookup, weights);
    case CV_32FC1:
      return _cfa_accumulate_core<_Tp, float>(cfa_image, acc, cntr, rmap, bayer_lookup, weights);
    default:
      break;
  }

  CF_ERROR("Not supported weights type=%d in cfa_accumulate (expected CV_8UC1 or CV_32FC1)", weights.type());
  return false;
}

static bool cfa_accumulate(cv::InputArray cfa_image,
    cv::Mat3f & acc, cv::Mat3f & cntr,
    const cv::Mat2f & rmap,
    const int bayer_lookup[2][2],
    cv::InputArray weights)
{
  INSTRUMENT_REGION("");

  if ( cfa_image.empty() || cfa_image.channels() != 1 ) {
    CF_ERROR("Expected non-empty single-channel raw bayer image, got channels=%d",
        cfa_image.channels());
    return false;
  }

  if ( acc.empty() || cntr.empty() || acc.size() != cntr.size() ) {
    CF_ERROR("Invalid or mismatched accumulator (%dx%d) and counter (%dx%d) sizes",
        acc.cols, acc.rows, cntr.cols, cntr.rows);
    return false;
  }

  CV_DISPATCH(cfa_image.depth(), _cfa_accumulate_dispatch_weights,
      cfa_image, acc, cntr, rmap, bayer_lookup, weights);

  CF_ERROR("APP BUG: BAD cfa_image.depth()=%d encountered in cfa_accumulate()", cfa_image.depth());
  return false;
}

void c_cfa_drizzle::generate_bayer_lookup_mask()
{
  switch (_colorid) {
    case COLORID_BAYER_RGGB:
      /*
       * R G
       * G B
       * */
      _cfa_lookup[0][0] = BAYER_R; _cfa_lookup[0][1] = BAYER_G;
      _cfa_lookup[1][0] = BAYER_G; _cfa_lookup[1][1] = BAYER_B;
      break;

    case COLORID_BAYER_GRBG:
      /*
       * G R
       * B G
       * */
      _cfa_lookup[0][0] = BAYER_G; _cfa_lookup[0][1] = BAYER_R;
      _cfa_lookup[1][0] = BAYER_B; _cfa_lookup[1][1] = BAYER_G;
      break;

    case COLORID_BAYER_GBRG:
      /*
       * G B
       * R G
       * */
      _cfa_lookup[0][0] = BAYER_G; _cfa_lookup[0][1] = BAYER_B;
      _cfa_lookup[1][0] = BAYER_R; _cfa_lookup[1][1] = BAYER_G;
      break;

    case COLORID_BAYER_BGGR:
      /*
       * B G
       * G R
       * */
      _cfa_lookup[0][0] = BAYER_B; _cfa_lookup[0][1] = BAYER_G;
      _cfa_lookup[1][0] = BAYER_G; _cfa_lookup[1][1] = BAYER_R;
      break;

    default:
      break;
  }
}

bool c_cfa_drizzle::add(cv::InputArray src, cv::InputArray weights)
{
  if ( src.empty() || src.channels() != 1 ) {
    CF_ERROR("Expected non-empty single-channel raw bayer image, got channels=%d", src.channels());
    return false;
  }

  const cv::Size src_size = src.size();

  cv::Size dst_size;

  switch (_scale) {
    case DRIZZLE_SCALE_10x:
      dst_size = src_size;
      break;
    case DRIZZLE_SCALE_15x:
      dst_size.width = src_size.width * 3 / 2;
      dst_size.height = src_size.height * 3 / 2;
      break;
    case DRIZZLE_SCALE_20x:
      dst_size.width = src_size.width * 2;
      dst_size.height = src_size.height * 2;
      break;
    case DRIZZLE_SCALE_30x:
      dst_size.width = src_size.width * 3;
      dst_size.height = src_size.height * 3;
      break;
    case DRIZZLE_SCALE_40x:
      dst_size.width = src_size.width * 4;
      dst_size.height = src_size.height * 4;
      break;

    default:
      CF_ERROR("Bad or not supported scale = %d requested", _scale);
      return false;
  }

  if ( true ) {
    std::scoped_lock lock(_mtx);

    if ( _accumulated_frames < 1 ) {
      _accumulator.create(dst_size);
      _counter.create(dst_size);
      _accumulator.setTo(cv::Scalar::all(0));
      _counter.setTo(cv::Scalar::all(0));
      _accumulated_frames = 0;
      generate_bayer_lookup_mask();
    }
    else if ( _accumulator.size() != dst_size ) {
      CF_ERROR("Expected destination size (%dx%d) does not match accumulator size (%dx%d)",
          dst_size.width, dst_size.height, _accumulator.cols, _accumulator.rows);
      return false;
    }
  }

  if ( !cfa_accumulate(src, _accumulator, _counter, _rmap, _cfa_lookup, weights) ) {
    CF_ERROR("cfa_accumulate() fails");
    return false;
  }

  ++_accumulated_frames;
  return true;
}

template<class _Tp, bool _NeedAvg, bool _NeedMask>
static void _compute_cfa_drizzle_output_impl(const cv::Mat3f & acc, const cv::Mat3f & cntr,
    cv::OutputArray avg, cv::OutputArray mask, float scale)
{
  constexpr float eps = 1e-5f;

  const cv::Size size = acc.size();

  cv::Mat dst_avg;
  if constexpr ( _NeedAvg ) {
    avg.create(size, CV_MAKETYPE(cv::DataType<_Tp>::depth, 3));
    dst_avg = avg.getMat();
  }

  cv::Mat1b dst_mask;
  if constexpr ( _NeedMask ) {
    mask.create(size, CV_8UC1);
    dst_mask = mask.getMat();
  }

  const uint8_t * const acc_base = acc.ptr();
  const size_t acc_stride = acc.step;
  const uint8_t * const cntr_base = cntr.ptr();
  const size_t cntr_stride = cntr.step;

  uint8_t * const avg_base = _NeedAvg ? dst_avg.ptr() : nullptr;
  const size_t avg_stride = _NeedAvg ? dst_avg.step : 0;
  uint8_t * const msk_base = _NeedMask ? dst_mask.ptr() : nullptr;
  const size_t msk_stride = _NeedMask ? dst_mask.step : 0;

  parallel_for(0, size.height, [=](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      const cv::Vec3f * const accp = (const cv::Vec3f *)(acc_base + y * acc_stride);
      const cv::Vec3f * const cntrp = (const cv::Vec3f *)(cntr_base + y * cntr_stride);
      cv::Vec<_Tp, 3> * __restrict avgp = _NeedAvg ? (cv::Vec<_Tp, 3> *)(avg_base + y * avg_stride) : nullptr;
      uint8_t * __restrict mskp = _NeedMask ? (msk_base + y * msk_stride) : nullptr;

      for ( int x = 0; x < size.width; ++x ) {
        const cv::Vec3f c = cntrp[x];

        if constexpr ( _NeedMask ) {
          mskp[x] = (c[0] > 0.0f || c[1] > 0.0f || c[2] > 0.0f) ? 255 : 0;
        }

        if constexpr ( _NeedAvg ) {
          const cv::Vec3f a = accp[x];
          avgp[x][0] = cv::saturate_cast<_Tp>(c[0] > eps ? (a[0] * scale / c[0]) : 0.0f);
          avgp[x][1] = cv::saturate_cast<_Tp>(c[1] > eps ? (a[1] * scale / c[1]) : 0.0f);
          avgp[x][2] = cv::saturate_cast<_Tp>(c[2] > eps ? (a[2] * scale / c[2]) : 0.0f);
        }
      }
    }
  });
}

template<class _Tp>
static bool _compute_cfa_drizzle_output(const cv::Mat3f & acc, const cv::Mat3f & cntr,
    cv::OutputArray avg, cv::OutputArray mask, float scale)
{
  const bool need_avg = avg.needed();
  const bool need_mask = mask.needed();

  if ( need_avg && need_mask ) {
    _compute_cfa_drizzle_output_impl<_Tp, true, true>(acc, cntr, avg, mask, scale);
  }
  else if ( need_avg ) {
    _compute_cfa_drizzle_output_impl<_Tp, true, false>(acc, cntr, avg, mask, scale);
  }
  else if ( need_mask ) {
    _compute_cfa_drizzle_output_impl<_Tp, false, true>(acc, cntr, avg, mask, scale);
  }

  return true;
}

bool c_cfa_drizzle::compute(cv::OutputArray avg, cv::OutputArray mask, double dscale, int ddepth) const
{
  if ( !avg.needed() && !mask.needed() ) {
    return true;
  }

  cv::Mat3f acc, cntr;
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

  if ( avg.fixedType() ) {
    ddepth = avg.depth();
  }
  else if ( ddepth < 0 ) {
    ddepth = CV_32F;
  }

  CV_DISPATCH(ddepth, _compute_cfa_drizzle_output, acc, cntr, avg, mask, float(dscale));
  CF_ERROR("APP BUG: BAD ddepth=%d encountered in c_cfa_drizzle::compute", ddepth);
  return false;
}


