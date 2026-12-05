/*
 * c_canvas_drizzle.cc
 *
 *  Created on: Dec 1, 2026
 *      Author: amyznikov
 */
#include "c_canvas_drizzle.h"
#include "rgb_drizzle.h"
#include "cfa_drizzle.h"
#include "weighted_average.h"
#include <core/settings/opencv_settings.h>
#include <core/proc/upscale_remap.h>
#include <core/proc/area_remap.h>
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
const c_enum_member * members_of<DRIZZLE_METHOD>()
{
  static const c_enum_member members[] = {
      { DRIZZLE_RGB, "RGB_DRIZZLE", "" },
      { DRIZZLE_CFA, "CFA_DRIZZLE", "" },
      { DRIZZLE_INTERPOLATE_LINEAR, "INTERPOLATE_LINEAR", "" },
      { DRIZZLE_INTERPOLATE_CUBIC, "INTERPOLATE_CUBIC", "" },
      { DRIZZLE_INTERPOLATE_AREA, "INTERPOLATE_AREA", "" },
      { DRIZZLE_INTERPOLATE_LANCZOS4, "INTERPOLATE_LANCZOS4", "" },
      { DRIZZLE_INTERPOLATE_NEAREST, "INTERPOLATE_NEAREST", "" },

      { DRIZZLE_RGB}
  };
  return members;
}

template<>
const c_enum_member * members_of<DRIZZLE_SCALE>()
{
  static const c_enum_member members[] = {
      { DRIZZLE_SCALE_10x, "DRIZZLE_x1.0", "" },
      { DRIZZLE_SCALE_15x, "DRIZZLE_x1.5", "" },
      { DRIZZLE_SCALE_20x, "DRIZZLE_x2.0", "" },
      { DRIZZLE_SCALE_30x, "DRIZZLE_x3.0", "" },
      { DRIZZLE_SCALE_40x, "DRIZZLE_x4.0", "" },
      { DRIZZLE_SCALE_10x}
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
  switch (scale) {
    case DRIZZLE_SCALE_10x: return 1.0;
    case DRIZZLE_SCALE_15x: return 1.5;
    case DRIZZLE_SCALE_20x: return 2.0;
    case DRIZZLE_SCALE_30x: return 3.0;
    case DRIZZLE_SCALE_40x: return 4.0;
    default: CF_ERROR("Bad or not supported scale = %d (%s) requested", scale, toCString(scale)); break;
  }
  return 0.0;
}

inline cv::Point c_canvas_drizzle::scalePoint(const cv::Point & p) const
{
  switch (_opts.scale) {
    case DRIZZLE_SCALE_10x: return p;
    case DRIZZLE_SCALE_15x: return cv::Point(p.x * 3 / 2, p.y * 3 / 2);
    case DRIZZLE_SCALE_20x: return cv::Point(p.x * 2, p.y * 2);
    case DRIZZLE_SCALE_30x: return cv::Point(p.x * 3, p.y * 3);
    case DRIZZLE_SCALE_40x: return cv::Point(p.x * 4, p.y * 4);
  }
  return cv::Point();
}

inline cv::Size c_canvas_drizzle::scaleSize(const cv::Size & size) const
{
  switch (_opts.scale) {
    case DRIZZLE_SCALE_10x: return size;
    case DRIZZLE_SCALE_15x: return cv::Size(size.width * 3 / 2, size.height * 3 / 2);
    case DRIZZLE_SCALE_20x: return cv::Size(size.width * 2, size.height * 2);
    case DRIZZLE_SCALE_30x: return cv::Size(size.width * 3, size.height * 3);
    case DRIZZLE_SCALE_40x: return cv::Size(size.width * 4, size.height * 4);
  }
  return cv::Size();
}

inline cv::Rect c_canvas_drizzle::scaleRect(const cv::Rect & rc) const
{
  switch (_opts.scale) {
    case DRIZZLE_SCALE_10x: return rc;
    case DRIZZLE_SCALE_15x: return cv::Rect(rc.x * 3 / 2, rc.y * 3 / 2, rc.width * 3 / 2, rc.height * 3 / 2);
    case DRIZZLE_SCALE_20x: return cv::Rect(rc.x * 2, rc.y * 2, rc.width * 2, rc.height * 2);
    case DRIZZLE_SCALE_30x: return cv::Rect(rc.x * 3, rc.y * 3, rc.width * 3, rc.height * 3);
    case DRIZZLE_SCALE_40x: return cv::Rect(rc.x * 4, rc.y * 4, rc.width * 4, rc.height * 4);
  }
  return cv::Rect();
}

inline cv::Rect c_canvas_drizzle::unscaleRect(const cv::Rect & rc) const
{
  switch (_opts.scale) {
    case DRIZZLE_SCALE_10x:
      return rc;
    case DRIZZLE_SCALE_15x:
      return cv::Rect((rc.x * 2 + 1) / 3, (rc.y * 2 + 1) / 3, (rc.width * 2 + 1) / 3, (rc.height * 2 + 1) / 3);
    case DRIZZLE_SCALE_20x:
      return cv::Rect((rc.x + 1) / 2, (rc.y + 1) / 2, (rc.width + 1) / 2, (rc.height + 1) / 2);
    case DRIZZLE_SCALE_30x:
      return cv::Rect((rc.x + 2) / 3, (rc.y + 2) / 3, (rc.width + 2) / 3, (rc.height + 2) / 3);
    case DRIZZLE_SCALE_40x:
      return cv::Rect((rc.x + 3) / 4, (rc.y + 3) / 4, (rc.width + 3) / 4, (rc.height + 3) / 4);
  }
  return cv::Rect();
}


void c_canvas_drizzle::clear()
{
  std::scoped_lock lock(_mtx);

  _accumulated_frames = 0;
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
  _rmap.release();
  _accumulated_frames = 0;
}

bool c_canvas_drizzle::validateInput(cv::InputArray _src, cv::InputArray _weights, cv::InputArray _rmap,
    int & out_required_acc_channels, int & out_required_cntr_channels) const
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

  switch (_opts.method) {
    case DRIZZLE_CFA:
      if( !cfa_input_expected ) {
        CF_ERROR("Bad combination of _colorid=%d and drizzle method=%d", _colorid, _opts.method);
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

    case DRIZZLE_RGB:
      if( cfa_input_expected ) {
        CF_ERROR("Bad combination of _colorid=%d and drizzle method=%d", _colorid, _opts.method);
        return false;
      }
      out_required_acc_channels = src_channels;
      out_required_cntr_channels = _weights.empty() ? 1 : _weights.channels();
      return true;

    case DRIZZLE_INTERPOLATE_LINEAR:
    case DRIZZLE_INTERPOLATE_CUBIC:
    case DRIZZLE_INTERPOLATE_AREA:
    case DRIZZLE_INTERPOLATE_LANCZOS4:
    case DRIZZLE_INTERPOLATE_NEAREST:
      if( cfa_input_expected ) {
        CF_ERROR("Bad combination of _colorid=%d and drizzle method=%d", _colorid, _opts.method);
        return false;
      }
      out_required_acc_channels = src_channels;
      out_required_cntr_channels = _weights.empty() ? 1 : _weights.channels();
      return true;

    default:
      CF_ERROR("Unknown or unsupported CANVAS_DRIZZLE_METHOD=%d", _opts.method);
      break;
  }

  return false;
}

bool c_canvas_drizzle::add(cv::InputArray src, cv::InputArray weights, cv::InputArray rmap)
{
  const double accScale = getAccScale(_opts.scale);
  if( accScale <= 0 ) {
    CF_ERROR("c_canvas_drizzle: bad scale=%d specified", _opts.scale);
    return false;
  }

  int requiredAccChannels = 0, requiredCntrChannels = 0;
  if( !validateInput(src, weights, rmap, requiredAccChannels, requiredCntrChannels) ) {
    CF_ERROR("c_canvas_drizzle: validateInput() fails");
    return false;
  }

  const cv::Size srcSize = src.size();
  const cv::Size scaledSrcSize = scaleSize(srcSize);
  const cv::Size requiredAccSize = scaledSrcSize;

  if ( true ) {
    std::scoped_lock lock(_mtx);

    if ( _accumulated_frames > 0 ) {
      if ( _acc.size() != requiredAccSize ) {
        CF_ERROR("Expected accumulator size (%dx%d) does not match actual accumulator size (%dx%d)",
            requiredAccSize.width, requiredAccSize.height, _acc.cols, _acc.rows);
        return false;
      }
    }
    else {
      const int accType = CV_MAKETYPE(CV_32F, requiredAccChannels);
      if( _acc.size() != requiredAccSize || _acc.type() != accType ) {
        _acc.create(requiredAccSize, accType);
      }
      _acc.setTo(cv::Scalar::all(0));

      const int cntrType = CV_MAKETYPE(CV_32F, requiredCntrChannels);
      if( _cntr.size() != requiredAccSize || _cntr.type() != cntrType ) {
        _cntr.create(requiredAccSize, cntrType);
      }
      _cntr.setTo(cv::Scalar::all(0));
      _accumulated_frames = 0;
    }
  }


  const double dropSize = _opts.drop_size;;

  switch (_opts.method) {
    case DRIZZLE_RGB: {
      if( !rgb_drizzle_accumulate(src, weights, _acc, _cntr, rmap, dropSize, accScale) ) {
        CF_ERROR("cfa_accumulate() fails");
        return false;
      }
      break;
    }
    case DRIZZLE_CFA: {
      if( !cfa_drizzle_accumulate(src, weights, _acc, _cntr, rmap, _cfa_lut, dropSize, accScale) ) {
        CF_ERROR("cfa_drizzle_accumulate() fails");
        return false;
      }
      break;
    }

    case DRIZZLE_INTERPOLATE_LINEAR:
    case DRIZZLE_INTERPOLATE_CUBIC:
    case DRIZZLE_INTERPOLATE_AREA:
    case DRIZZLE_INTERPOLATE_LANCZOS4:
    case DRIZZLE_INTERPOLATE_NEAREST: {
      cv::Mat remapped_src, remapped_weights;
      if ( rmap.empty() ) {
        remapped_src = src.getMat();
        if ( !weights.empty() ) {
          remapped_weights = weights.getMat();
        }
      }
      else {
        cv::Mat current_remap;
        if ( _opts.scale == DRIZZLE_SCALE_10x ) {
          current_remap = rmap.getMat();
        }
        else {
          upscaleRemap(rmap, _rmap, scaledSrcSize);
          current_remap = _rmap;
        }

        const cv::InterpolationFlags interpolion = interpolationFlags(_opts.method);
        if ( interpolion == cv::INTER_AREA ) {
          if( !areaRemap(src, weights, current_remap, remapped_src, remapped_weights, -1, dropSize) ) {
            CF_ERROR("areaRemap() fails");
            return false;
          }
        }
        else {
          cv::remap(src, remapped_src, current_remap, cv::noArray(), interpolion, cv::BORDER_REFLECT101);
          if ( weights.empty() ) {
            cv::remap(cv::Mat1b(src.size(), 255), remapped_weights, current_remap, cv::noArray(),
                cv::INTER_NEAREST, cv::BORDER_CONSTANT);
          }
          else if ( weights.depth() == CV_8U ) {
            cv::remap(weights, remapped_weights, current_remap, cv::noArray(),
                cv::INTER_NEAREST, cv::BORDER_CONSTANT);
          }
          else {
            cv::remap(weights, remapped_weights, current_remap, cv::noArray(),
                cv::INTER_LINEAR, cv::BORDER_CONSTANT);
          }
        }
      }

      if ( !weighted_average_update(remapped_src, remapped_weights, _acc, _cntr) ) {
        CF_ERROR("weighted_average_update() fails");
        return false;
      }

      break;
    }
    default:
      CF_ERROR("Bad or not supported drizzle method %d requested", _opts.method);
      return false;
  }


  ++_accumulated_frames;
  return true;
}

bool c_canvas_drizzle::compute(cv::OutputArray avg, cv::OutputArray mask, double dscale, int ddepth) const
{
  if ( !avg.needed() && !mask.needed() ) {
    return true;
  }

  cv::Mat acc, cntr;
  int accumulated_frames = 0;

  synchronized([&]() {
    acc = _acc;
    cntr = _cntr;
    accumulated_frames = _accumulated_frames;
  });

  if ( accumulated_frames < 1 ) {
    CF_ERROR("no frames");
    return false;
  }


  switch (_opts.method) {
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
      CF_ERROR("Bad or not supported drizzle method %d requested", _opts.method);
      return false;
  }

  return true;
}

bool serialize_canvas_drizzle_options(c_config_setting section, bool save, c_canvas_drizzle_options & opts)
{
  //SERIALIZE_OPTION(section, save, opts, canvasSize);
  SERIALIZE_OPTION(section, save, opts, method);
  SERIALIZE_OPTION(section, save, opts, scale);
  SERIALIZE_OPTION(section, save, opts, drop_size);
  if ( auto group = SERIALIZE_GROUP(section, save, "rgb") ) {
  }
  if ( auto group = SERIALIZE_GROUP(section, save, "cfa") ) {
  }
  if ( auto group = SERIALIZE_GROUP(section, save, "interpolate") ) {
    // SERIALIZE_OPTION(group, save, opts.interpolate, method);
  }

  return true;
}

