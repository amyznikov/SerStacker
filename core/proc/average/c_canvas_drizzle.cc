/*
 * c_canvas_drizzle.cc
 *
 *  Created on: Dec 1, 2026
 *      Author: amyznikov
 */
#include "c_canvas_drizzle.h"
#include "bilinear_splatting.h"
#include "rgb_drizzle.h"
#include "cfa_drizzle.h"
#include "weighted_average.h"
#include <core/settings/opencv_settings.h>
#include <core/proc/upscale_remap.h>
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


template<>
const c_enum_member * members_of<CANVAS_MODE>()
{
  static const c_enum_member members[] = {
      { CANVAS_MODE_FIXED, "FIXED", "" },
      { CANVAS_MODE_TRACKING, "TRACKING", "" },
      //{ CANVAS_MODE_MOSAIC, "MOSAIC", "" },
      { CANVAS_MODE_FIXED } // default, must be last
  };
  return members;
}

template<>
const c_enum_member * members_of<DRIZZLE_METHOD>()
{
  static const c_enum_member members[] = {
      { DRIZZLE_BILINEAR_SPLATTING, "BILINEAR_SPLATTING", "" },
      { DRIZZLE_RGB, "RGB_DRIZZLE", "" },
      { DRIZZLE_CFA, "CFA_DRIZZLE", "" },
      { DRIZZLE_INTERPOLATE_LINEAR, "INTERPOLATE_LINEAR", "" },
      { DRIZZLE_INTERPOLATE_CUBIC, "INTERPOLATE_CUBIC", "" },
      { DRIZZLE_INTERPOLATE_AREA, "INTERPOLATE_AREA", "" },
      { DRIZZLE_INTERPOLATE_LANCZOS4, "INTERPOLATE_LANCZOS4", "" },
      { DRIZZLE_INTERPOLATE_NEAREST, "INTERPOLATE_NEAREST", "" },
      { DRIZZLE_RGB}  // default, must be last
  };
  return members;
}

static cv::InterpolationFlags interpolationFlags(DRIZZLE_METHOD m)
{
  switch (m) {
    case DRIZZLE_INTERPOLATE_LINEAR: return cv::INTER_LINEAR;
    case DRIZZLE_INTERPOLATE_CUBIC: return cv::INTER_CUBIC;
    case DRIZZLE_INTERPOLATE_AREA:return cv::INTER_AREA;
    case DRIZZLE_INTERPOLATE_LANCZOS4:return cv::INTER_LANCZOS4;
    case DRIZZLE_INTERPOLATE_NEAREST:return cv::INTER_NEAREST;
  }
  return cv::INTER_MAX;
}


void c_canvas_drizzle::generate_cfa_lut()
{
  switch (_colorid) {
    case COLORID_BAYER_RGGB:
      /*
       * R G
       * G B
       * */
      _cfa_lut[0][0] = CFA_COLOR_R; _cfa_lut[0][1] = CFA_COLOR_G;
      _cfa_lut[1][0] = CFA_COLOR_G; _cfa_lut[1][1] = CFA_COLOR_B;
      break;

    case COLORID_BAYER_GRBG:
      /*
       * G R
       * B G
       * */
      _cfa_lut[0][0] = CFA_COLOR_G; _cfa_lut[0][1] = CFA_COLOR_R;
      _cfa_lut[1][0] = CFA_COLOR_B; _cfa_lut[1][1] = CFA_COLOR_G;
      break;

    case COLORID_BAYER_GBRG:
      /*
       * G B
       * R G
       * */
      _cfa_lut[0][0] = CFA_COLOR_G; _cfa_lut[0][1] = CFA_COLOR_B;
      _cfa_lut[1][0] = CFA_COLOR_R; _cfa_lut[1][1] = CFA_COLOR_G;
      break;

    case COLORID_BAYER_BGGR:
      /*
       * B G
       * G R
       * */
      _cfa_lut[0][0] = CFA_COLOR_B; _cfa_lut[0][1] = CFA_COLOR_G;
      _cfa_lut[1][0] = CFA_COLOR_G; _cfa_lut[1][1] = CFA_COLOR_R;
      break;

    default:
      break;
  }
}


double c_canvas_drizzle::getAccScale(DRIZZLE_SCALE scale)
{
  return get_acc_scale(scale);
}

int c_canvas_drizzle::getGridStep(DRIZZLE_SCALE scale)
{
  return get_grid_step(scale);
}

int c_canvas_drizzle::scaleMargin(int v) const
{
  return scale_margin(v, _opts.drizzleScale);
}

inline cv::Point c_canvas_drizzle::scalePoint(const cv::Point & p) const
{
  return scale_point(p, _opts.drizzleScale);
}

inline cv::Size c_canvas_drizzle::scaleSize(const cv::Size & size) const
{
  return scale_size(size, _opts.drizzleScale);
}

inline cv::Rect c_canvas_drizzle::scaleRect(const cv::Rect & rc) const
{
  return scale_rect(rc, _opts.drizzleScale);
}

inline cv::Rect c_canvas_drizzle::unscaleRect(const cv::Rect & rc) const
{
  return unscale_rect(rc, _opts.drizzleScale);
}

inline cv::Size c_canvas_drizzle::unscaleSize(const cv::Size & size) const
{
  return unscale_size(size, _opts.drizzleScale);
}


void c_canvas_drizzle::clear()
{
  std::scoped_lock lock(_mtx);

  _accumulated_frames = 0;
  _lastAccBox = cv::Rect();
  if ( !_acc.empty() ) {
    _acc.setTo(0);
  }
  if ( !_cntr.empty() ) {
    _cntr.setTo(0);
  }
}

void c_canvas_drizzle::release()
{
  _acc.release();
  _cntr.release();
  _accumulated_frames = 0;
}

bool c_canvas_drizzle::validateInput(cv::InputArray _src, cv::InputArray _weights, cv::InputArray _rmap,
    bool have_cuv, int & out_required_acc_channels, int & out_required_cntr_channels) const
{
  if( _src.empty() ) {
    CF_ERROR("Input image is empty");
    return false;
  }

  const cv::Size src_size = _src.size();
  const int src_channels = _src.channels();

  if( !_rmap.empty() && _rmap.type() != CV_32FC2 ) {
    CF_ERROR("Bad _rmap type=%d. Must be CV_32FC2", _rmap.type());
    return false;
  }

  if( !_weights.empty() ) {
    const cv::Size wmap_size = _weights.size();
    const int wmap_channels = _weights.channels();

    if( wmap_size != src_size ) {
      CF_ERROR("weights (%dx%d) and src (%dx%d) images must have same size",
          wmap_size.width, wmap_size.height, src_size.width, src_size.height);
      return false;
    }

    if( wmap_channels != 1 && wmap_channels != src_channels ) {
      CF_ERROR("Mismatched weights channels=%d for src channels=%d", wmap_channels, src_channels);
      return false;
    }
  }

  const bool cfa_input_expected = is_bayer_pattern(_colorid);

  switch (_opts.drizzleMethod) {
    case DRIZZLE_BILINEAR_SPLATTING:
      if( cfa_input_expected ) {
        CF_ERROR("Bad combination of _colorid=%d and drizzle method=%d", _colorid, _opts.drizzleMethod);
        return false;
      }
      out_required_acc_channels = src_channels;
      //out_required_cntr_channels = _weights.empty() ? 1 : _weights.channels();
      out_required_cntr_channels = have_cuv ? src_channels : _weights.empty() ? 1 : _weights.channels();
      return true;

    case DRIZZLE_RGB:
      if ( cfa_input_expected ) {
        CF_ERROR("Bad combination of _colorid=%d and drizzle method=%d", _colorid, _opts.drizzleMethod);
        return false;
      }
      out_required_acc_channels = src_channels;
      out_required_cntr_channels = have_cuv ? src_channels : _weights.empty() ? 1 : _weights.channels();
      return true;

    case DRIZZLE_CFA:
      if( !cfa_input_expected ) {
        CF_ERROR("Bad combination of _colorid=%d and drizzle method=%d", _colorid, _opts.drizzleMethod);
        return false;
      }
      if( src_channels != 1 || (src_size.width & 1) || (src_size.height & 1) ) {
        CF_ERROR("CANVAS_CFA_DRIZZLE requires 1-channel even-sized raw CFA image, got %dx%d %d channels",
            src_size.width, src_size.height, src_channels);
        return false;
      }
      if( !_weights.empty() && _weights.channels() != 1 ) {
        CF_ERROR("CANVAS_CFA_DRIZZLE requires 1-channel weights, got %d channels", _weights.channels());
        return false;
      }
      out_required_acc_channels = 3;
      out_required_cntr_channels = 3;
      return true;

    case DRIZZLE_INTERPOLATE_LINEAR:
    case DRIZZLE_INTERPOLATE_CUBIC:
    case DRIZZLE_INTERPOLATE_AREA:
    case DRIZZLE_INTERPOLATE_LANCZOS4:
    case DRIZZLE_INTERPOLATE_NEAREST:
      if( cfa_input_expected ) {
        CF_ERROR("Bad combination of _colorid=%d and drizzle method=%d", _colorid, _opts.drizzleMethod);
        return false;
      }
      out_required_acc_channels = src_channels;
      out_required_cntr_channels = _weights.empty() ? 1 : _weights.channels();
      // out_required_cntr_channels = have_cuv ? src_channels : _weights.empty() ? 1 : _weights.channels();
      return true;

    default:
      CF_ERROR("Unknown or unsupported CANVAS_DRIZZLE_METHOD=%d", _opts.drizzleMethod);
      break;
  }

  return false;
}


cv::Size c_canvas_drizzle::computeRequiredAccSize(const cv::Size & unscaledInputFramesize) const
{
  switch(_opts.canvasMode)
  {
    case CANVAS_MODE_FIXED: {
      return scaleSize(unscaledInputFramesize);
    }

    case CANVAS_MODE_TRACKING: {
      const int W = unscaledInputFramesize.width;
      const int H = unscaledInputFramesize.height;
      const int MARGIN = _opts.trackingMode.FRAME_MARGIN;
      const cv::Size minimumSize(W + 8 * MARGIN, H + 8 * MARGIN);
      const cv::Size requestedSize(_opts.trackingMode.canvasSize);
      return scaleSize(cv::Size(std::max(minimumSize.width, requestedSize.width),
          std::max(minimumSize.height, requestedSize.height)));
    }

    // NOT IMPLEMENTED, DON'T USE
//    case CANVAS_MODE_MOSAIC: {
//      const int W = unscaledInputFramesize.width;
//      const int H = unscaledInputFramesize.height;
//      const int MARGIN = _opts.mosaicMode.FRAME_MARGIN;
//      const cv::Size minimumSize(W + 8 * MARGIN, H + 8 * MARGIN);
//      const cv::Size requestedSize(_opts.mosaicMode.canvasSize);
//      return scaleSize(cv::Size(std::max(minimumSize.width, requestedSize.width),
//          std::max(minimumSize.height, requestedSize.height)));
//    }
  }

  // Bad canvas mode
  return cv::Size();
}

void c_canvas_drizzle::maintainCanvasBoundaries(cv::Rect & accbbox)
{
  if ( _acc.empty() || accbbox.width <= 0 || accbbox.height <= 0 ) {
    return;
  }

  int accMargin = 0;
  switch (_opts.canvasMode) {
    case CANVAS_MODE_TRACKING:
      accMargin = scaleMargin(_opts.trackingMode.FRAME_MARGIN);
      break;
//    case CANVAS_MODE_MOSAIC:
//      accMargin = scaleMargin(_opts.mosaicMode.FRAME_MARGIN);
//      break;
    default:
      return;
  }

  // Grid alignment step (for 1.5x, the shift must be a multiple of 3 pixels [acc] == 2 pixels [camera])
  const int step = getGridStep(_opts.drizzleScale);
  const int alignedStepShift = ((2 * accMargin + step - 1) / step) * step;

  int shift_x = 0, shift_y = 0;

  if ( accbbox.x < accMargin ) {
    shift_x = alignedStepShift;
  }
  else if ( (accbbox.x + accbbox.width) >= _acc.cols - accMargin ) {
    shift_x = -alignedStepShift;
  }

  if ( accbbox.y < accMargin ) {
    shift_y = alignedStepShift;
  }
  else if ( (accbbox.y + accbbox.height) >= _acc.rows - accMargin ) {
    shift_y = -alignedStepShift;
  }

  if ( shift_x || shift_y ) {

    const int copy_w = _acc.cols - std::abs(shift_x);
    const int copy_h = _acc.rows - std::abs(shift_y);
    if ( copy_w > 0 && copy_h > 0 ) {

      const int src_x = (shift_x > 0) ? 0 : -shift_x;
      const int src_y = (shift_y > 0) ? 0 : -shift_y;
      const int dst_x = (shift_x > 0) ? shift_x : 0;
      const int dst_y = (shift_y > 0) ? shift_y : 0;
      const cv::Rect src_roi(src_x, src_y, copy_w, copy_h);
      const cv::Rect dst_roi(dst_x, dst_y, copy_w, copy_h);

      cv::Mat new_accum = cv::Mat::zeros(_acc.size(), _acc.type());
      cv::Mat new_counter = cv::Mat::zeros(_cntr.size(), _cntr.type());

      _acc(src_roi).copyTo(new_accum(dst_roi));
      _cntr(src_roi).copyTo(new_counter(dst_roi));
      _acc = new_accum;
      _cntr = new_counter;
      accbbox.x += shift_x;
      accbbox.y += shift_y;
    }
  }
}

bool c_canvas_drizzle::add(cv::InputArray src, cv::InputArray weights, cv::InputArray rmap, const cv::Point & tl,
    const cv::Mat2f cuv[/*src.channels*/])
{
  INSTRUMENT_REGION("");

  const double accScale = getAccScale(_opts.drizzleScale);
  if( accScale <= 0 ) {
    CF_ERROR("c_canvas_drizzle: bad scale=%d specified", _opts.drizzleScale);
    return false;
  }

  int requiredAccChannels = 0, requiredCntrChannels = 0;
  if( !validateInput(src, weights, rmap, cuv != nullptr, requiredAccChannels, requiredCntrChannels) ) {
    CF_ERROR("c_canvas_drizzle: validateInput() fails");
    return false;
  }

  const cv::Size srcSize = src.size();
  const cv::Size gridSize = rmap.empty() ? srcSize : rmap.size();
  const cv::Size accGridSize = scaleSize(gridSize);

  cv::Point unscaledTopLeft(0, 0);
  cv::Point accTopLeft(0, 0);
  cv::Rect accDstROI;

  if( true ) {
    std::scoped_lock lock(_mtx);

    const cv::Size accSize = computeRequiredAccSize(srcSize);
    if( accSize.empty() ) {
      CF_ERROR("c_canvas_drizzle: computeRequiredAccSize() fails for canvasMode=%d", _opts.canvasMode);
      return false;
    }

    if( _accumulated_frames > 0 ) {
      if( _acc.size() != accSize ) {
        CF_ERROR("Expected accumulator size (%dx%d) does not match actual accumulator size (%dx%d)",
            accSize.width, accSize.height, _acc.cols, _acc.rows);
        return false;
      }
    }
    else {
      _accumulated_frames = 0;
      const int accType = CV_MAKETYPE(CV_32F, requiredAccChannels);
      if( _acc.size() != accSize || _acc.type() != accType ) {
        _acc.create(accSize, accType);
      }
      _acc.setTo(cv::Scalar::all(0));

      const int cntrType = CV_MAKETYPE(CV_32F, requiredCntrChannels);
      if( _cntr.size() != accSize || _cntr.type() != cntrType ) {
        _cntr.create(accSize, cntrType);
      }
      _cntr.setTo(cv::Scalar::all(0));
    }

    const cv::Rect accFullRect(0, 0, accSize.width, accSize.height);
    switch (_opts.canvasMode) {
      case CANVAS_MODE_FIXED: {
        accTopLeft = cv::Point(0, 0);
        accDstROI = accFullRect;
        break;
      }

      //case CANVAS_MODE_MOSAIC:
      case CANVAS_MODE_TRACKING: {
        if( _accumulated_frames > 0 ) {
          unscaledTopLeft = tl;
          accTopLeft = scalePoint(tl);
        }
        else {
          // Put very first frame into center of accumulator (aligned to grid step)
          const int step = getGridStep(_opts.drizzleScale);
          accTopLeft.x = (((accSize.width - accGridSize.width) / 2) / step) * step;
          accTopLeft.y = (((accSize.height - accGridSize.height) / 2) / step) * step;
          unscaledTopLeft = unscaleRect(cv::Rect(accTopLeft.x, accTopLeft.y, 0, 0)).tl();
        }

        accDstROI = cv::Rect(accTopLeft.x, accTopLeft.y, accGridSize.width, accGridSize.height) & accFullRect;
        break;
      }

      default:
        CF_ERROR("Bad canvasMode=%d", _opts.canvasMode);
        return false;
    }
  }


  const cv::Mat2f reference_rmap = rmap.getMat();
  const double dropSize = _opts.dropSize;

  switch (_opts.drizzleMethod) {
    case DRIZZLE_BILINEAR_SPLATTING: {
      if( !bilinear_splatting_accumulate(src, weights, _acc, _cntr, rmap, accScale, accTopLeft, cuv) ) {
        CF_ERROR("rgb_drizzle_accumulate() fails");
        return false;
      }
      break;
    }
    case DRIZZLE_RGB: {
      if( !rgb_drizzle_accumulate(src, weights, _acc, _cntr, rmap, dropSize, accScale, accTopLeft, cuv) ) {
        CF_ERROR("rgb_drizzle_accumulate() fails");
        return false;
      }
      break;
    }
    case DRIZZLE_CFA: {
      if( !cfa_drizzle_accumulate(src, weights, _acc, _cntr, rmap, _cfa_lut, dropSize, accScale, accTopLeft, cuv) ) {
        CF_ERROR("cfa_drizzle_accumulate() fails");
        return false;
      }
      break;
    }

    case DRIZZLE_INTERPOLATE_LINEAR:
    case DRIZZLE_INTERPOLATE_CUBIC:
    case DRIZZLE_INTERPOLATE_AREA:
    case DRIZZLE_INTERPOLATE_LANCZOS4:
    case DRIZZLE_INTERPOLATE_NEAREST:
      if ( !accDstROI.empty() ) {

        const cv::Rect remappedValidROI(accDstROI.x - accTopLeft.x, accDstROI.y - accTopLeft.y,
            accDstROI.width, accDstROI.height);

        cv::Mat remapped_src, remapped_weights;

        if ( !scaled_remap(src, weights, reference_rmap, _opts.drizzleScale,
            interpolationFlags(_opts.drizzleMethod), remappedValidROI,
            remapped_src, remapped_weights, cuv) ) {
            CF_ERROR("scaled_remap() fails");
          return false;
        }

        if ( !weighted_average_update(remapped_src, remapped_weights, _acc(accDstROI), _cntr(accDstROI)) ) {
          CF_ERROR("weighted_average_update() fails");
          return false;
        }
      }
      break;

    default:
      CF_ERROR("Bad or not supported drizzle method %d requested", _opts.drizzleMethod);
      return false;
  }

  if( true ) {
    std::scoped_lock lock(_mtx);
    ++_accumulated_frames;

    if( !accDstROI.empty() ) {
      _lastAccBox = accDstROI;
    }

    if( _opts.canvasMode == CANVAS_MODE_TRACKING ) {
      maintainCanvasBoundaries(_lastAccBox);
    }
  }

  return true;
}

bool c_canvas_drizzle::compute_internal(const cv::Mat & acc, const cv::Mat & cntr,
    cv::OutputArray avg, cv::OutputArray mask,
    double dscale, int ddepth) const
{
  INSTRUMENT_REGION("");

  switch (_opts.drizzleMethod) {
    case DRIZZLE_BILINEAR_SPLATTING: {
      if ( !bilinear_splatting_compute(acc, cntr, avg, mask, dscale, ddepth) ) {
        CF_ERROR("rgb_drizzle_compute() fails");
        return false;
      }
      break;
    }
    case DRIZZLE_RGB: {
      if ( !rgb_drizzle_compute(acc, cntr, avg, mask, dscale, ddepth) ) {
        CF_ERROR("rgb_drizzle_compute() fails");
        return false;
      }
      break;
    }
    case DRIZZLE_CFA: {
      if ( !cfa_drizzle_compute(acc, cntr, avg, mask, dscale, ddepth) ) {
        CF_ERROR("cfa_drizzle_compute() fails");
        return false;
      }
      break;
    }
    case DRIZZLE_INTERPOLATE_LINEAR:
    case DRIZZLE_INTERPOLATE_CUBIC:
    case DRIZZLE_INTERPOLATE_AREA:
    case DRIZZLE_INTERPOLATE_LANCZOS4:
    case DRIZZLE_INTERPOLATE_NEAREST: {
      if ( !weighted_average_compute(acc, cntr, avg, mask, dscale, ddepth) ) {
        CF_ERROR("weighted_average_compute() fails");
        return false;
      }
      break;
    }
    default:
      CF_ERROR("Bad or not supported drizzle method %d requested", _opts.drizzleMethod);
      return false;
  }

  return true;
}

bool c_canvas_drizzle::compute(cv::OutputArray avg, cv::OutputArray mask, double dscale, int ddepth) const
{
  INSTRUMENT_REGION("");

  if ( !avg.needed() && !mask.needed() ) {
    return true;
  }

  cv::Mat acc, cntr;
  int accumulated_frames = 0;

  synchronized([&]() {
    acc = _acc, cntr = _cntr;
    accumulated_frames = _accumulated_frames;
  });

  if ( accumulated_frames < 1 ) {
    CF_ERROR("no frames");
    return false;
  }

  return compute_internal(acc, cntr, avg, mask, dscale, ddepth);
}


bool c_canvas_drizzle::getReferenceCrop(cv::OutputArray avg, cv::OutputArray mask, cv::Rect & outBbox) const
{
  INSTRUMENT_REGION("");

  cv::Mat acc, cntr;
  cv::Rect lastAccBox;
  int accumulated_frames = 0;

  synchronized([&]() {
    acc = _acc, cntr = _cntr;
    lastAccBox = _lastAccBox;
    accumulated_frames = _accumulated_frames;
  });

  if ( accumulated_frames < 1 ) {
    CF_ERROR("no frames");
    return false;
  }

  cv::Rect accCropBox;

  switch (_opts.canvasMode) {
    case CANVAS_MODE_FIXED: {
      accCropBox = cv::Rect(0, 0, acc.cols, acc.rows);
      break;
    }

    case CANVAS_MODE_TRACKING: {
      if ( lastAccBox.empty() ) {
        CF_ERROR("Empty _lastAccBox in CANVAS_MODE_TRACKING");
        return false;
      }

      // Align the rectangle to scaling grid (critical for DRIZZLE_SCALE_15x, where the step size is 3)
      // so that unscaleRect(accCropBox) results in integer values ​​without any phase shift

      const int accMargin = scaleMargin(_opts.trackingMode.FRAME_MARGIN);

      const cv::Rect expanded =
          cv::Rect(lastAccBox.x - accMargin, lastAccBox.y - accMargin,
              lastAccBox.width + 2 * accMargin, lastAccBox.height + 2 * accMargin) &
              cv::Rect(0, 0, acc.cols, acc.rows);

      const int step = getGridStep(_opts.drizzleScale);
      const int x0 = (expanded.x / step) * step;
      const int y0 = (expanded.y / step) * step;
      const int x1 = (expanded.br().x / step) * step;
      const int y1 = (expanded.br().y / step) * step;

      accCropBox = cv::Rect(x0, y0, x1 - x0, y1 - y0);
      break;
    }

//    case CANVAS_MODE_MOSAIC: {
//      CF_ERROR("FIXME: CANVAS_MODE_MOSAIC is not yet implemented");
//      return false;
//    }

    default:
      CF_ERROR("Bad canvasMode=%d", _opts.canvasMode);
      return false;
  }

  if ( accCropBox.empty() ) {
    CF_ERROR("Empty accCropBox computed");
    return false;
  }

  if ( !compute_internal(acc(accCropBox), cntr(accCropBox), avg, mask, 1.0, -1) ) {
    CF_ERROR("compute_internal() fails");
    return false;
  }

  // Downscale output image back to original 1:1 camera scale if required
  const cv::Rect unscaledBox = unscaleRect(accCropBox);
  if ( _opts.drizzleScale != DRIZZLE_SCALE_10x ) {
    const cv::Size unscaledSize = unscaledBox.size();
    if ( avg.needed() ) {
      cv::resize(avg, avg, unscaledSize, 0, 0, cv::INTER_AREA);
    }
    if ( mask.needed() ) {
      if ( mask.depth() == CV_8U ) {
        cv::resize(mask, mask, unscaledSize, 0, 0, cv::INTER_NEAREST);
      }
      else {
        cv::resize(mask, mask, unscaledSize, 0, 0, cv::INTER_AREA);
      }
    }
  }

  outBbox = unscaledBox;

  return true;
}

////////////////////////

bool serialize_canvas_drizzle_options(c_config_setting section, bool save, c_canvas_drizzle_options & opts)
{
  SERIALIZE_OPTION(section, save, opts, canvasMode);
  SERIALIZE_OPTION(section, save, opts, drizzleMethod);
  SERIALIZE_OPTION(section, save, opts, drizzleScale);
  SERIALIZE_OPTION(section, save, opts, dropSize);

  if ( auto group = SERIALIZE_GROUP(section, save, "bilinear_splatting") ) {
  }
  if ( auto group = SERIALIZE_GROUP(section, save, "rgb") ) {
  }
  if ( auto group = SERIALIZE_GROUP(section, save, "cfa") ) {
  }
  if ( auto group = SERIALIZE_GROUP(section, save, "interpolate") ) {
  }
  if ( auto group = SERIALIZE_GROUP(section, save, "fixedMode") ) {
  }
  if ( auto group = SERIALIZE_GROUP(section, save, "trackingMode") ) {
    SERIALIZE_OPTION(group, save, opts.trackingMode, canvasSize);
  }
  if ( auto group = SERIALIZE_GROUP(section, save, "mosaicMode") ) {
    SERIALIZE_OPTION(group, save, opts.mosaicMode, canvasSize);
  }

  return true;
}

