/*
 * c_canvas_average.cc
 *
 *  Created on: Nov 28, 2026
 *      Author: amyznikov
 */
#include "c_frame_accumulation.h"
#include "weighted_average.h"
#include <core/proc/pixtype.h>
#include <core/proc/run-loop.h>
#include <core/proc/reduce_channels.h>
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


cv::Size c_canvas_average::computeCanvasSize(const cv::Size & inputFrameSize)
{
  const int W = inputFrameSize.width;
  const int H = inputFrameSize.height;
  return cv::Size(W + 8 * FRAME_MARGIN, H + 8 * FRAME_MARGIN);
}

void c_canvas_average::clear()
{
  std::scoped_lock lock(_mtx);

  _accumulator.release();
  _weights.release();
  _accumulated_frames = 0;
  _last_bbox = cv::Rect();
}

void c_canvas_average::reset()
{
  std::scoped_lock lock(_mtx);

  _accumulated_frames = 0;
  _last_bbox = cv::Rect();
  if ( !_accumulator.empty() ) {
    _accumulator.setTo(0);
  }
  if ( !_weights.empty() ) {
    _weights.setTo(0);
  }
}

void c_canvas_average::maintainCanvasBoundaries(cv::Rect & bbox)
{
  if (_accumulator.empty() || bbox.width <= 0 || bbox.height <= 0) {
    return;
  }

  const int margin = FRAME_MARGIN;

  int shift_x = 0;
  int shift_y = 0;

  if( bbox.x < margin ) {
    shift_x = 2 * margin;
  }
  else if( (bbox.x + bbox.width) >= _accumulator.cols - margin ) {
    shift_x = -2 * margin;
  }

  if( bbox.y < margin ) {
    shift_y = 2 * margin;
  }
  else if( (bbox.y + bbox.height) >= _accumulator.rows - margin ) {
    shift_y = -2 * margin;
  }

  if ( shift_x || shift_y ) {

    const int copy_w = _accumulator.cols - std::abs(shift_x);
    const int copy_h = _accumulator.rows - std::abs(shift_y);
    if (copy_w > 0 && copy_h > 0)  {

      const int src_x = (shift_x > 0) ? 0 : -shift_x;
      const int src_y = (shift_y > 0) ? 0 : -shift_y;
      const int dst_x = (shift_x > 0) ? shift_x : 0;
      const int dst_y = (shift_y > 0) ? shift_y : 0;
      const cv::Rect src_roi(src_x, src_y, copy_w, copy_h);
      const cv::Rect dst_roi(dst_x, dst_y, copy_w, copy_h);

      cv::Mat new_accum = cv::Mat::zeros(_accumulator.size(), _accumulator.type());
      cv::Mat new_counter = cv::Mat::zeros(_weights.size(), _weights.type());

      _accumulator(src_roi).copyTo(new_accum(dst_roi));
      _weights(src_roi).copyTo(new_counter(dst_roi));
      _accumulator = new_accum;
      _weights = new_counter;
      bbox.x += shift_x;
      bbox.y += shift_y;
    }
  }
}

bool c_canvas_average::add(cv::InputArray remapped_image, cv::InputArray remapped_weights_or_mask,
    const cv::Point & tl /* top-left position in accumulator to insert image */)
{
  INSTRUMENT_REGION("");

  cv::Mat img = remapped_image.getMat();
  cv::Mat weights = remapped_weights_or_mask.getMat();
  if (img.empty()) {
    CF_ERROR("input image is empty");
    return false;
  }

  if ( true ) {
    std::scoped_lock lock(_mtx);

    if( !_accumulated_frames ) {
      const cv::Size frameSize = img.size();
      const cv::Size computedCanvasSize = computeCanvasSize(frameSize);
      const cv::Size canvasSize(std::max(_canvasSize.width, computedCanvasSize.width),
          std::max(_canvasSize.height, computedCanvasSize.height));

      const int target_x = canvasSize.width / 2 - frameSize.width / 2;
      const int target_y = canvasSize.height / 2 - frameSize.height / 2;

      if( _accumulator.size() != canvasSize || _accumulator.type() != img.type() ) {
        _accumulator = cv::Mat::zeros(canvasSize, img.type());
      }

      const int wcn = (!weights.empty() && weights.channels() == img.channels()) ? img.channels() : 1;
      const int wtype = CV_MAKETYPE(CV_32F, wcn);
      if ( _weights.size() != canvasSize || _weights.type() != wtype ) {
        _weights = cv::Mat::zeros(canvasSize, wtype);
      }

      _last_bbox = cv::Rect(target_x, target_y, frameSize.width, frameSize.height);
    }
    else {
      cv::Rect dstRoi(tl.x, tl.y, img.cols, img.rows);
      maintainCanvasBoundaries(dstRoi);

      const cv::Rect dstIntersect = dstRoi & cv::Rect(0, 0, _accumulator.cols, _accumulator.rows);
      if( dstIntersect.empty() ) {
        CF_ERROR("Bad Remapped image ROI: completely outside the canvas boundaries");
        return true; // ignore this error
      }

      const cv::Rect srcRoi(dstIntersect.x - dstRoi.x, dstIntersect.y - dstRoi.y,
          dstIntersect.width, dstIntersect.height);

      img = img(srcRoi);
      if( !weights.empty() ) {
        weights = weights(srcRoi);
      }

      _last_bbox = dstIntersect;
    }
  };

  weighted_average_update(img, weights, _accumulator(_last_bbox), _weights(_last_bbox));
  ++_accumulated_frames;
  return true;
}

/*
 * Return fragment of canvas limited by requested rbbox or full canvas if rbbox is empty
 * */
bool c_canvas_average::compute(cv::OutputArray avg, cv::OutputArray mask,
    double dscale, int ddepth, const cv::Rect & rbbox /*= cv::Rect()*/) const
{
  INSTRUMENT_REGION("");

  cv::Mat local_accumulator;
  cv::Mat local_weights;
  int local_accumulated_frames = 0;

  synchronized([&]() {
    local_accumulator = _accumulator;
    local_weights = _weights;
    local_accumulated_frames = _accumulated_frames;
  });

  if ( local_accumulated_frames < 1 || local_accumulator.empty() ) {
    return false;
  }

  const cv::Rect cbox = cv::Rect(0, 0, local_accumulator.cols, local_accumulator.rows);
  const cv::Rect bbox = rbbox.empty() ? cbox : (rbbox & cbox);
  if ( bbox.empty() ) {
    return false;
  }

  if ( avg.needed() ) {
    if ( ddepth < 0 ) {
      ddepth = avg.fixedType() ? avg.depth() : local_accumulator.depth();
    }
    if( ddepth == local_accumulator.depth() && std::abs(dscale - 1) <= FLT_EPSILON ) {
      local_accumulator(bbox).copyTo(avg);
    }
    else {
      local_accumulator(bbox).convertTo(avg, ddepth, dscale);
    }
  }

  if ( mask.needed() ) {
    if ( local_weights.channels() == 1 || (mask.fixedType() && mask.channels() == local_weights.channels()) ) {
      cv::compare(local_weights(bbox), 0, mask, cv::CMP_GT);
    }
    else {
      cv::Mat w_max;
      reduce_color_channels(local_weights(bbox), w_max, cv::REDUCE_MAX);
      cv::compare(w_max, 0, mask, cv::CMP_GT);
    }
  }

  return true;
}




#if 0 // Old draft code to be removed after fixing acc top left pixel issues
template<>
const c_enum_member * members_of<CANVAS_DRIZZLE_METHOD>()
{
  static const c_enum_member members[] = {
      { CANVAS_RGB_DRIZZLE, "RGB_DRIZZLE", "" },
      { CANVAS_CFA_DRIZZLE, "CFA_DRIZZLE", "" },
      { CANVAS_INTERPOLATE, "INTERPOLATE", "" },
      { CANVAS_RGB_DRIZZLE}
  };
  return members;
}


bool c_canvas_drizzle::generate_cfa_lut(COLORID colorid, int lut[2][2])
{
  switch (colorid) {
    case COLORID_BAYER_MYYC:
      case COLORID_BAYER_RGGB:
      lut[0][0] = CFA_R;
      lut[0][1] = CFA_G;
      lut[1][0] = CFA_G;
      lut[1][1] = CFA_B;
      return true;

    case COLORID_BAYER_YMCY:
      case COLORID_BAYER_GRBG:
      lut[0][0] = CFA_G;
      lut[0][1] = CFA_R;
      lut[1][0] = CFA_B;
      lut[1][1] = CFA_G;
      return true;

    case COLORID_BAYER_YCMY:
      case COLORID_BAYER_GBRG:
      lut[0][0] = CFA_G;
      lut[0][1] = CFA_B;
      lut[1][0] = CFA_R;
      lut[1][1] = CFA_G;
      return true;

    case COLORID_BAYER_CYYM:
      case COLORID_BAYER_BGGR:
      lut[0][0] = CFA_B;
      lut[0][1] = CFA_G;
      lut[1][0] = CFA_G;
      lut[1][1] = CFA_R;
      return true;

    default:
      return false;
  }
}

double c_canvas_drizzle::getAccScale(DRIZZLE_SCALE scale)
{
  switch (scale) {
    case DRIZZLE_SCALE_10x:
      return 1.0;
    case DRIZZLE_SCALE_15x:
      return 1.5;
    case DRIZZLE_SCALE_20x:
      return 2.0;
    case DRIZZLE_SCALE_30x:
      return 3.0;
    case DRIZZLE_SCALE_40x:
      return 4.0;
    default:
      CF_ERROR("Bad or not supported scale = %d (%s) requested", scale, toCString(scale));
      break;
  }
  return 0.0;
}

inline cv::Point c_canvas_drizzle::scalePoint(const cv::Point & p) const
{
  switch (_opts.scale) {
    case DRIZZLE_SCALE_10x:
      return p;
    case DRIZZLE_SCALE_15x:
      return cv::Point(p.x * 3 / 2, p.y * 3 / 2);
    case DRIZZLE_SCALE_20x:
      return cv::Point(p.x * 2, p.y * 2);
    case DRIZZLE_SCALE_30x:
      return cv::Point(p.x * 3, p.y * 3);
    case DRIZZLE_SCALE_40x:
      return cv::Point(p.x * 4, p.y * 4);
  }
  return cv::Point();
}

inline cv::Size c_canvas_drizzle::scaleSize(const cv::Size & size) const
{
  switch (_opts.scale) {
    case DRIZZLE_SCALE_10x:
      return size;
    case DRIZZLE_SCALE_15x:
      return cv::Size(size.width * 3 / 2, size.height * 3 / 2);
    case DRIZZLE_SCALE_20x:
      return cv::Size(size.width * 2, size.height * 2);
    case DRIZZLE_SCALE_30x:
      return cv::Size(size.width * 3, size.height * 3);
    case DRIZZLE_SCALE_40x:
      return cv::Size(size.width * 4, size.height * 4);
  }
  return cv::Size();
}

inline cv::Rect c_canvas_drizzle::scaleRect(const cv::Rect & rc) const
{
  switch (_opts.scale) {
    case DRIZZLE_SCALE_10x:
      return rc;
    case DRIZZLE_SCALE_15x:
      return cv::Rect(rc.x * 3 / 2, rc.y * 3 / 2, rc.width * 3 / 2, rc.height * 3 / 2);
    case DRIZZLE_SCALE_20x:
      return cv::Rect(rc.x * 2, rc.y * 2, rc.width * 2, rc.height * 2);
    case DRIZZLE_SCALE_30x:
      return cv::Rect(rc.x * 3, rc.y * 3, rc.width * 3, rc.height * 3);
    case DRIZZLE_SCALE_40x:
      return cv::Rect(rc.x * 4, rc.y * 4, rc.width * 4, rc.height * 4);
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

cv::Size c_canvas_drizzle::computeUnscaledCanvasSize(const cv::Size & srcFrameSize) const
{
  const int W = srcFrameSize.width;
  const int H = srcFrameSize.height;
  // return cv::Size(W + 8 * FRAME_MARGIN, H + 8 * FRAME_MARGIN);
  return cv::Size(std::max(_opts.canvasSize.width, W + 8 * FRAME_MARGIN),
      std::max(_opts.canvasSize.height, H + 8 * FRAME_MARGIN));
}

void c_canvas_drizzle::clear()
{
  std::scoped_lock lock(_mtx);

  _acc.release();
  _cntr.release();
  _accumulated_frames = 0;
  _last_bbox = cv::Rect();
}

void c_canvas_drizzle::reset()
{
  std::scoped_lock lock(_mtx);

  _accumulated_frames = 0;
  _last_bbox = cv::Rect();
  if( !_acc.empty() ) {
    _acc.setTo(0);
  }
  if( !_cntr.empty() ) {
    _cntr.setTo(0);
  }
}

void c_canvas_drizzle::maintainCanvasBoundaries(cv::Rect & bbox, int margin)
{
  if( _acc.empty() || bbox.width <= 0 || bbox.height <= 0 ) {
    return;
  }

  int shift_x = 0;
  int shift_y = 0;

  if( bbox.x < margin ) {
    shift_x = 2 * margin;
  }
  else if( (bbox.x + bbox.width) >= _acc.cols - margin ) {
    shift_x = -2 * margin;
  }

  if( bbox.y < margin ) {
    shift_y = 2 * margin;
  }
  else if( (bbox.y + bbox.height) >= _acc.rows - margin ) {
    shift_y = -2 * margin;
  }

  if( shift_x || shift_y ) {
    const int copy_w = _acc.cols - std::abs(shift_x);
    const int copy_h = _acc.rows - std::abs(shift_y);

    if( copy_w > 0 && copy_h > 0 ) {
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
      bbox.x += shift_x;
      bbox.y += shift_y;
    }
  }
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
    case CANVAS_CFA_DRIZZLE:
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

    case CANVAS_RGB_DRIZZLE:
      if( cfa_input_expected ) {
        CF_ERROR("Bad combination of _colorid=%d and drizzle method=%d", _colorid, _opts.method);
        return false;
      }
      out_required_acc_channels = src_channels;
      out_required_cntr_channels = _weights.empty() ? 1 : _weights.channels();
      return true;

    case CANVAS_INTERPOLATE:
      if( cfa_input_expected ) {
        CF_ERROR("Bad combination of _colorid=%d and drizzle method=%d", _colorid, _opts.method);
        return false;
      }
      out_required_acc_channels = src_channels;
      out_required_cntr_channels = _weights.empty() ? 1 : _weights.channels();
      return true;

    default:
      CF_ERROR("Unknown or unsupported CANVAS_DRIZZLE_METHOD=%d", _opts.method);
      return false;
  }
}

bool c_canvas_drizzle::add(cv::InputArray _src, cv::InputArray _weights,
    cv::InputArray _rmap, const cv::Point & tl /* top-left position in unscaled canvas */)
{
  INSTRUMENT_REGION("");

  const double accScale = getAccScale(_opts.scale);
  if( accScale <= 0 ) {
    CF_ERROR("c_canvas_drizzle: bad scale=%d specified", _opts.scale);
    return false;
  }

  int requiredAccChannels = 0, requiredCntrChannels = 0;
  if( !validateInput(_src, _weights, _rmap, requiredAccChannels, requiredCntrChannels) ) {
    CF_ERROR("c_canvas_drizzle: validateInput() fails");
    return false;
  }

  const cv::Size srcSize = _src.size();
  const cv::Size remapSize = _rmap.empty() ? srcSize : _rmap.size();
  const cv::Size scaledRemapSize = scaleSize(remapSize);
  if( scaledRemapSize.empty() ) {
    CF_ERROR("Invalid scaledRemapSize (%dx%d)", scaledRemapSize.width, scaledRemapSize.height);
    return false;
  }

  const int scaledMargin = cvRound(FRAME_MARGIN * accScale);
  cv::Point accTopLeft;
  //cv::Rect dstRoi;

  if( true ) {
    std::scoped_lock lock(_mtx);

    if( _accumulated_frames == 0 ) {
      if( _opts.method == CANVAS_CFA_DRIZZLE && !generate_cfa_lut(_colorid, _cfa_lut) ) {
        CF_ERROR("Failed to generate CFA LUT for colorid=%d (%s)", _colorid, toCString(_colorid));
        return false;
      }

      const cv::Size accSize = computeUnscaledCanvasSize(srcSize);
      const cv::Size scaledAccSize = scaleSize(accSize);
      const int target_x = scaledAccSize.width / 2 - scaledRemapSize.width / 2;
      const int target_y = scaledAccSize.height / 2 - scaledRemapSize.height / 2;

      const int accType = CV_MAKETYPE(CV_32F, requiredAccChannels);
      if( _acc.size() != scaledAccSize || _acc.type() != accType ) {
        _acc.create(scaledAccSize, accType);
      }
      _acc.setTo(cv::Scalar::all(0));

      const int cntrType = CV_MAKETYPE(CV_32F, requiredCntrChannels);
      if( _cntr.size() != scaledAccSize || _cntr.type() != cntrType ) {
        _cntr.create(scaledAccSize, cntrType);
      }
      _cntr.setTo(cv::Scalar::all(0));

      _last_bbox = cv::Rect(target_x, target_y, scaledRemapSize.width, scaledRemapSize.height);
      //dstRoi = _last_bbox;
      accTopLeft = _last_bbox.tl();
    }
    else {
      if( _acc.channels() != requiredAccChannels || _cntr.channels() != requiredCntrChannels ) {
        CF_ERROR("Frame format mismatch during accumulation: acc_ch=%d (req=%d), cntr_ch=%d (req=%d)",
            _acc.channels(), requiredAccChannels, _cntr.channels(), requiredCntrChannels);
        return false;
      }

      const cv::Point stl = scalePoint(tl);
      cv::Rect dstRoi(stl.x, stl.y, scaledRemapSize.width, scaledRemapSize.height);
      maintainCanvasBoundaries(dstRoi, scaledMargin);

      const cv::Rect canvasRect(0, 0, _acc.cols, _acc.rows);
      const cv::Rect dstIntersect = dstRoi & canvasRect;
      if( dstIntersect.empty() ) {
        CF_ERROR("Bad Remapped image ROI: completely outside the canvas boundaries");
        return true; // ignore frame outside canvas
      }

      _last_bbox = dstIntersect;
      accTopLeft = dstRoi.tl();
    }
  }

  switch (_opts.method) {
    case CANVAS_RGB_DRIZZLE:
      if( !rgb_drizzle_accumulate(_src, _weights, _acc, _cntr, _rmap, 1./accScale, accScale, accTopLeft) ) {
        CF_ERROR("rgb_drizzle_accumulate() fails");
        return false;
      }
      break;
    case CANVAS_CFA_DRIZZLE:
      if( !cfa_drizzle_accumulate(_src, _weights, _acc, _cntr, _rmap, _cfa_lut, 1./accScale, accScale, accTopLeft) ) {
        CF_ERROR("cfa_drizzle_accumulate() fails");
        return false;
      }
      break;
    case CANVAS_INTERPOLATE: {
      cv::Mat remapped_src, remapped_weights;
      if ( _rmap.empty() ) {
        if ( _opts.scale == DRIZZLE_SCALE_10x ) {
          remapped_src = _src.getMat();
          if ( !_weights.empty() ) {
            remapped_weights = _weights.getMat();
          }
        }
        else {
          const cv::Size scaledSize = scaleSize(_src.size());
          cv::resize(_src, remapped_src, scaledSize, 0, 0, _opts.interpolate.interpolation);
          if ( !_weights.empty() ) {
            const int interpolation = (remapped_weights.depth() == CV_8U) ? cv::INTER_NEAREST : cv::INTER_LINEAR;
            cv::resize(_weights, remapped_weights, scaledSize, 0, 0, interpolation);
          }
        }
      }
      else {
        cv::Mat current_remap;
        if ( _opts.scale == DRIZZLE_SCALE_10x ) {
          current_remap = _rmap.getMat();
        }
        else {
          upscaleRemap(_rmap, _scaled_rmap, scaleSize(_rmap.size()));
          current_remap = _scaled_rmap;
        }
        cv::remap(_src, remapped_src, current_remap, cv::noArray(), _opts.interpolate.interpolation, cv::BORDER_REFLECT101);
        if ( !_weights.empty() ) {
          const int interpolation = (_weights.depth() == CV_8U) ? cv::INTER_NEAREST : cv::INTER_LINEAR;
          cv::remap(_weights, remapped_weights, current_remap, cv::noArray(), interpolation, cv::BORDER_CONSTANT);
        }
      }

      const cv::Rect canvasRect(0, 0, _acc.cols, _acc.rows);
      const cv::Rect dstRect(accTopLeft.x, accTopLeft.y, remapped_src.cols, remapped_src.rows);
      const cv::Rect accROI = dstRect & canvasRect;
      if ( accROI.empty() ) {
        CF_ERROR("Bad Remapped image ROI: completely outside the canvas boundaries");
        return true;
      }

      const cv::Rect srcROI(accROI.x - accTopLeft.x, accROI.y - accTopLeft.y, accROI.width, accROI.height);

      remapped_src = remapped_src(srcROI);
      if ( !remapped_weights.empty() ) {
        remapped_weights = remapped_weights(srcROI);
      }

      cv::Mat acc = _acc(accROI);
      cv::Mat cntr = _cntr(accROI);

      if ( !weighted_average_update(remapped_src, remapped_weights, acc, cntr) ) {
        CF_ERROR("weighted_average_update() fails");
        return false;
      }
      break;
    }
    default:
      CF_ERROR("Unknown or unsupported CANVAS_DRIZZLE_METHOD=%d", _opts.method);
      return false;
  }

  ++_accumulated_frames;
  return true;
}

bool c_canvas_drizzle::compute(cv::OutputArray avg, cv::OutputArray mask,
    double dscale, int ddepth, const cv::Rect & rbbox /*= cv::Rect()*/) const
{
  INSTRUMENT_REGION("");
  if( !avg.needed() && !mask.needed() ) {
    return true;
  }

  cv::Mat local_accumulator;
  cv::Mat local_counter;
  CANVAS_DRIZZLE_METHOD local_method = CANVAS_RGB_DRIZZLE;
  int local_accumulated_frames = 0;

  synchronized([&] {
    local_accumulator = _acc;
    local_counter = _cntr;
    local_method = _opts.method;
    local_accumulated_frames = _accumulated_frames;
  });

  if( local_accumulated_frames < 1 || local_accumulator.empty() ) {
    return false;
  }

  switch (local_method) {
    case CANVAS_CFA_DRIZZLE:
      if( !cfa_drizzle_compute(local_accumulator, local_counter, avg, mask, dscale, ddepth, rbbox) ) {
        CF_ERROR("cfa_drizzle_compute() fails");
        return false;
      }
      break;
    case CANVAS_RGB_DRIZZLE:
      if( !rgb_drizzle_compute(local_accumulator, local_counter, avg, mask, dscale, ddepth, rbbox) ) {
        CF_ERROR("rgb_drizzle_compute() fails");
        return false;
      }
      break;
    case CANVAS_INTERPOLATE:
      if ( !weighted_average_compute(local_accumulator, local_counter, avg, mask, dscale, ddepth, rbbox)) {
        CF_ERROR("weighted_average_compute() fails");
        return false;
      }
      break;
    default:
      CF_ERROR("Unknown or unsupported CANVAS_DRIZZLE_METHOD=%d", local_method);
      return false;
  }

  return true;
}

bool c_canvas_drizzle::get_reference_crop(cv::OutputArray ref_img, cv::OutputArray ref_mask,
    cv::Rect & outbbox, double dscale, int ddepth) const
{
  INSTRUMENT_REGION("");

  if ( !ref_img.needed() && !ref_mask.needed() ) {
    return true;
  }

  cv::Mat local_accumulator;
  cv::Mat local_counter;
  cv::Rect local_bbox;
  DRIZZLE_SCALE local_scale = DRIZZLE_SCALE_10x;
  CANVAS_DRIZZLE_METHOD local_method = CANVAS_RGB_DRIZZLE;
  int local_accumulated_frames = 0;

  synchronized([&]() {
    local_accumulator = _acc;
    local_counter = _cntr;
    local_bbox = _last_bbox;
    local_scale = _opts.scale;
    local_method = _opts.method;
    local_accumulated_frames = _accumulated_frames;
  });

  if ( local_accumulated_frames < 1 || local_accumulator.empty() || local_bbox.empty() ) {
    return false;
  }

  // Fast path: 1.0x scale needs no downscaling
  if ( local_scale == DRIZZLE_SCALE_10x ) {
    outbbox = local_bbox;
    return compute(ref_img, ref_mask, dscale, ddepth, local_bbox);
  }

  if ( ref_img.needed() && ddepth < 0 ) {
    ddepth = ref_img.fixedType() ? ref_img.depth() : CV_32F;
  }

  cv::Mat hi_img, hi_mask;
  cv::OutputArray out_img = ref_img.needed() ? cv::OutputArray(hi_img) : cv::OutputArray(cv::noArray());
  cv::OutputArray out_mask = ref_mask.needed() ? cv::OutputArray(hi_mask) : cv::OutputArray(cv::noArray());

  switch (local_method) {
    case CANVAS_RGB_DRIZZLE:
      if ( !rgb_drizzle_compute(local_accumulator, local_counter, out_img, out_mask, dscale, ddepth, local_bbox) ) {
        CF_ERROR("rgb_drizzle_compute() fails");
        return false;
      }
      break;
    case CANVAS_CFA_DRIZZLE:
      if ( !cfa_drizzle_compute(local_accumulator, local_counter, out_img, out_mask, dscale, ddepth, local_bbox) ) {
        CF_ERROR("cfa_drizzle_compute() fails");
        return false;
      }
      break;
    case CANVAS_INTERPOLATE:
      if ( !weighted_average_compute(local_accumulator, local_counter, out_img, out_mask, dscale, ddepth, local_bbox)) {
        CF_ERROR("weighted_average_compute() fails");
        return false;
      }
      break;
    default:
      CF_ERROR("Unknown or unsupported CANVAS_DRIZZLE_METHOD=%d", local_method);
      return false;
  }

  outbbox = unscaleRect(local_bbox);

  if ( ref_img.needed() ) {
    cv::resize(hi_img, ref_img, outbbox.size(), 0, 0, cv::INTER_AREA);
  }

  if ( ref_mask.needed() ) {
    cv::resize(hi_mask, ref_mask, outbbox.size(), 0, 0, cv::INTER_NEAREST);
  }

  return true;
}

bool serialize_canvas_drizzle_options(c_config_setting section, bool save, c_canvas_drizzle_options & opts)
{
  SERIALIZE_OPTION(section, save, opts, canvasSize);
  SERIALIZE_OPTION(section, save, opts, method);
  SERIALIZE_OPTION(section, save, opts, scale);
  return true;
}
#endif

