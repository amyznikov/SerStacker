/*
 * c_canvas_drizzle.cc
 *
 *  Created on: Dec 1, 2026
 *      Author: amyznikov
 */
#include "c_frame_accumulation.h"
#include "rgb_drizzle.h"
#include "cfa_drizzle.h"
#include "weighted_average.h"
#include <core/proc/pixtype.h>
#include <core/proc/run-loop.h>
#include <core/ssprintf.h>
#include <core/debug.h>

namespace {

// Upscale backward rmap (defined on unscaled srcSize grid) to scaledDstSize grid
// preserving pixel-center alignment: fx_src = (x_dst + 0.5) * (srcW / dstW) - 0.5
static cv::Mat2f upscale_backward_rmap(const cv::Mat2f & rmap, const cv::Size & scaledDstSize)
{
  if( rmap.empty() || rmap.size() == scaledDstSize ) {
    return rmap;
  }

  cv::Mat2f map_xy(scaledDstSize);
  const float scale_x = float(rmap.cols) / float(scaledDstSize.width);
  const float scale_y = float(rmap.rows) / float(scaledDstSize.height);
  const float offset_x = 0.5f * scale_x - 0.5f;
  const float offset_y = 0.5f * scale_y - 0.5f;

  parallel_for(0, scaledDstSize.height, [&](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      cv::Vec2f * row = map_xy.ptr<cv::Vec2f>(y);
      const float sy = y * scale_y + offset_y;
      for ( int x = 0; x < scaledDstSize.width; ++x ) {
        row[x] = cv::Vec2f(x * scale_x + offset_x, sy);
      }
    }
  });

  cv::Mat2f scaled_rmap;
  cv::remap(rmap, scaled_rmap, map_xy, cv::noArray(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
  return scaled_rmap;
}

// Build backward remap on scaledDstSize grid with strict pixel-center alignment:
// fx_src = (x_dst + 0.5) * (srcW / dstW) - 0.5
static cv::Mat2f build_scaled_rmap(const cv::Mat2f & rmap, const cv::Size & srcSize, const cv::Size & scaledDstSize)
{
  if ( !rmap.empty() && rmap.size() == scaledDstSize ) {
    return rmap;
  }

  cv::Mat2f map_xy(scaledDstSize);
  const float scale_x = float(srcSize.width) / float(scaledDstSize.width);
  const float scale_y = float(srcSize.height) / float(scaledDstSize.height);
  const float offset_x = 0.5f * scale_x - 0.5f;
  const float offset_y = 0.5f * scale_y - 0.5f;

  parallel_for(0, scaledDstSize.height, [&](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      cv::Vec2f * row = map_xy.ptr<cv::Vec2f>(y);
      const float sy = y * scale_y + offset_y;
      for ( int x = 0; x < scaledDstSize.width; ++x ) {
        row[x] = cv::Vec2f(x * scale_x + offset_x, sy);
      }
    }
  });

  if ( rmap.empty() ) {
    return map_xy;
  }

  cv::Mat2f scaled_rmap;
  cv::remap(rmap, scaled_rmap, map_xy, cv::noArray(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
  return scaled_rmap;
}

} // namespace

bool c_canvas_drizzle::generate_cfa_lut(COLORID colorid, int lut[2][2])
{
  switch (colorid) {
    case COLORID_BAYER_MYYC:
    case COLORID_BAYER_RGGB:
      lut[0][0] = CFA_R; lut[0][1] = CFA_G;
      lut[1][0] = CFA_G; lut[1][1] = CFA_B;
      return true;

    case COLORID_BAYER_YMCY:
    case COLORID_BAYER_GRBG:
      lut[0][0] = CFA_G; lut[0][1] = CFA_R;
      lut[1][0] = CFA_B; lut[1][1] = CFA_G;
      return true;

    case COLORID_BAYER_YCMY:
    case COLORID_BAYER_GBRG:
      lut[0][0] = CFA_G; lut[0][1] = CFA_B;
      lut[1][0] = CFA_R; lut[1][1] = CFA_G;
      return true;

    case COLORID_BAYER_CYYM:
    case COLORID_BAYER_BGGR:
      lut[0][0] = CFA_B; lut[0][1] = CFA_G;
      lut[1][0] = CFA_G; lut[1][1] = CFA_R;
      return true;

    default:
      return false;
  }
}

cv::Size c_canvas_drizzle::scaleSize(const cv::Size & size, DRIZZLE_SCALE scale)
{
  switch (scale) {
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
    default:
      break;
  }
  return cv::Size();
}

cv::Size c_canvas_drizzle::computeCanvasSize(const cv::Size & srcFrameSize)
{
  const int W = srcFrameSize.width;
  const int H = srcFrameSize.height;
  return cv::Size(W + 8 * FRAME_MARGIN, H + 8 * FRAME_MARGIN);
}

void c_canvas_drizzle::clear()
{
  std::scoped_lock lock(_mtx);

  _accumulator.release();
  _cntr.release();
  _accumulated_frames = 0;
  _last_bbox = cv::Rect();
}

void c_canvas_drizzle::reset()
{
  std::scoped_lock lock(_mtx);

  _accumulated_frames = 0;
  _last_bbox = cv::Rect();
  if( !_accumulator.empty() ) {
    _accumulator.setTo(0);
  }
  if( !_cntr.empty() ) {
    _cntr.setTo(0);
  }
}

void c_canvas_drizzle::maintainCanvasBoundaries(cv::Rect & bbox, int margin)
{
  if( _accumulator.empty() || bbox.width <= 0 || bbox.height <= 0 ) {
    return;
  }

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

  if( shift_x || shift_y ) {
    const int copy_w = _accumulator.cols - std::abs(shift_x);
    const int copy_h = _accumulator.rows - std::abs(shift_y);

    if( copy_w > 0 && copy_h > 0 ) {
      const int src_x = (shift_x > 0) ? 0 : -shift_x;
      const int src_y = (shift_y > 0) ? 0 : -shift_y;
      const int dst_x = (shift_x > 0) ? shift_x : 0;
      const int dst_y = (shift_y > 0) ? shift_y : 0;

      const cv::Rect src_roi(src_x, src_y, copy_w, copy_h);
      const cv::Rect dst_roi(dst_x, dst_y, copy_w, copy_h);

      cv::Mat new_accum = cv::Mat::zeros(_accumulator.size(), _accumulator.type());
      cv::Mat new_counter = cv::Mat::zeros(_cntr.size(), _cntr.type());

      _accumulator(src_roi).copyTo(new_accum(dst_roi));
      _cntr(src_roi).copyTo(new_counter(dst_roi));

      _accumulator = new_accum;
      _cntr = new_counter;
      bbox.x += shift_x;
      bbox.y += shift_y;
    }
  }
}

//bool c_canvas_drizzle::validateInput(cv::InputArray _src, cv::InputArray _weights, cv::InputArray _rmap,
//    int & out_requred_acc_channels, int & out_requred_cntr_channels) const
//{
//  if ( _src.empty() ) {
//    CF_ERROR("Input image is empty");
//    return false;
//  }
//
//  if ( !_rmap.empty() && _rmap.type() != CV_32FC2 ) {
//    CF_ERROR("Bad _rmap type. Must be CV_32FC2");
//    return false;
//  }
//
//  const cv::Size src_size = _src.size();
//  const int src_channels = _src.channels();
//
//  if ( !_weights.empty() ) {
//
//    const cv::Size wmap_size = _weights.size();
//    const int wmap_channels = _weights.channels();
//
//    if ( wmap_size != src_size  ) {
//      CF_ERROR("weights and src images must have same size");
//      return false;
//    }
//
//    if( wmap_channels != 1 && wmap_channels != src_channels ) {
//      CF_ERROR("Mismatched weights channels=%d for src channels=%d", wmap_channels, src_channels);
//      return false;
//    }
//  }
//
//
//  const bool cfa_input_expected = is_bayer_pattern(_opts.colorid);
//
//  switch (_opts.method) {
//    case CANVAS_CFA_DRIZZLE:
//      if ( !cfa_input_expected ) {
//        CF_ERROR("Bad combination of _opts.colorid=%d and drizzle method", _opts.colorid, _opts.method);
//        return false;
//      }
//      if( src_channels != 1 || (src_size.width & 1) || (src_size.height & 1) ) {
//        CF_ERROR("CANVAS_CFA_DRIZZLE requires 1-channel even-sixzed raw CFA image, got %dxd %d channels",
//            src_size.width, src_size.height, src_channels);
//        return false;
//      }
//      out_requred_acc_channels = 3;
//      out_requred_cntr_channels = 3;
//      return true;
//
//    case CANVAS_RGB_DRIZZLE:
//      if( cfa_input_expected ) {
//        CF_ERROR("Bad combination of _opts.colorid=%d and drizzle method", _opts.colorid, _opts.method);
//        return false;
//      }
//      out_requred_acc_channels = src_channels;
//      out_requred_cntr_channels = _weights.empty() ? 1 : _weights.channels();
//      return true;
//
//    case CANVAS_INTERPOLATE:
//      if( cfa_input_expected ) {
//        CF_ERROR("Bad combination of _opts.colorid=%d and drizzle method", _opts.colorid, _opts.method);
//        return false;
//      }
//      out_requred_acc_channels = src_channels;
//      out_requred_cntr_channels = _weights.empty() ? 1 : _weights.channels();
//      return true;
//
//    default:
//      CF_ERROR("Unknown CANVAS_DRIZZLE_METHOD=%d", _opts.method);
//      return false;
//  }
//}

bool c_canvas_drizzle::validateInput(cv::InputArray _src, cv::InputArray _weights, cv::InputArray _rmap,
    int & out_requred_acc_channels, int & out_requred_cntr_channels) const
{
  if ( _src.empty() ) {
    CF_ERROR("Input image is empty");
    return false;
  }

  const cv::Size src_size = _src.size();
  const int src_channels = _src.channels();

  if ( !_rmap.empty() ) {
    if ( _rmap.type() != CV_32FC2 ) {
      CF_ERROR("Bad _rmap type=%d. Must be CV_32FC2", _rmap.type());
      return false;
    }
    if ( _rmap.size() != src_size ) {
      CF_ERROR("Bad _rmap size (%dx%d). Must match src size (%dx%d)",
          _rmap.cols(), _rmap.rows(), src_size.width, src_size.height);
      return false;
    }
  }

  if ( !_weights.empty() ) {
    const cv::Size wmap_size = _weights.size();
    const int wmap_channels = _weights.channels();

    if ( wmap_size != src_size ) {
      CF_ERROR("weights (%dx%d) and src (%dx%d) images must have same size",
          wmap_size.width, wmap_size.height, src_size.width, src_size.height);
      return false;
    }

    if ( wmap_channels != 1 && wmap_channels != src_channels ) {
      CF_ERROR("Mismatched weights channels=%d for src channels=%d", wmap_channels, src_channels);
      return false;
    }
  }

  const bool cfa_input_expected = is_bayer_pattern(_opts.colorid);

  switch (_opts.method) {
    case CANVAS_CFA_DRIZZLE:
      if ( !cfa_input_expected ) {
        CF_ERROR("Bad combination of _opts.colorid=%d and drizzle method=%d", _opts.colorid, _opts.method);
        return false;
      }
      if ( src_channels != 1 || (src_size.width & 1) || (src_size.height & 1) ) {
        CF_ERROR("CANVAS_CFA_DRIZZLE requires 1-channel even-sized raw CFA image, got %dx%d %d channels",
            src_size.width, src_size.height, src_channels);
        return false;
      }
      if ( !_weights.empty() && _weights.channels() != 1 ) {
        CF_ERROR("CANVAS_CFA_DRIZZLE requires 1-channel weights, got %d channels", _weights.channels());
        return false;
      }
      out_requred_acc_channels = 3;
      out_requred_cntr_channels = 3;
      return true;

    case CANVAS_RGB_DRIZZLE:
      if ( cfa_input_expected ) {
        CF_ERROR("Bad combination of _opts.colorid=%d and drizzle method=%d", _opts.colorid, _opts.method);
        return false;
      }
      out_requred_acc_channels = src_channels;
      out_requred_cntr_channels = _weights.empty() ? 1 : _weights.channels();
      return true;

    case CANVAS_INTERPOLATE:
      if ( cfa_input_expected ) {
        CF_ERROR("Bad combination of _opts.colorid=%d and drizzle method=%d", _opts.colorid, _opts.method);
        return false;
      }
      out_requred_acc_channels = src_channels;
      out_requred_cntr_channels = _weights.empty() ? 1 : _weights.channels();
      return true;

    default:
      CF_ERROR("Unknown CANVAS_DRIZZLE_METHOD=%d", _opts.method);
      return false;
  }
}

bool c_canvas_drizzle::add(cv::InputArray _src, cv::InputArray _weights,
    cv::InputArray _rmap, const cv::Point & tl /* top-left position in unscaled canvas */)
{
  INSTRUMENT_REGION("");

  int requred_acc_channels = 0, requred_cntr_channels = 0;

  if ( !validateInput(_src, _weights, _rmap, requred_acc_channels, requred_cntr_channels) ) {
    CF_ERROR("c_canvas_drizzle: validateInput() fails");
    return false;
  }

  const cv::Size srcSize = _src.size();
  const cv::Size scaledFrameSize = scaleSize(srcSize, _opts.scale);
  if ( scaledFrameSize.empty() ) {
    CF_ERROR("Bad or not supported scale = %d requested", _opts.scale);
    return false;
  }

  const float scale_factor = float(scaledFrameSize.width) / float(srcSize.width);
  const int scaled_margin = cvRound(FRAME_MARGIN * scale_factor);

  cv::Mat src = _src.getMat();
  cv::Mat weights = _weights.getMat();
  cv::Mat2f rmap = _rmap.getMat();
  cv::Mat acc_roi;
  cv::Mat cntr_roi;
  cv::Rect dstRoi;
  cv::Rect dstIntersect;
  bool is_clipped = false;

  if ( true ) {
    std::scoped_lock lock(_mtx);

    if ( _accumulated_frames == 0 ) {

      if ( _opts.method == CANVAS_CFA_DRIZZLE ) {
        if ( !generate_cfa_lut(_opts.colorid, _cfa_lut) ) {
          CF_ERROR("Failed to generate CFA LUT for colorid=%d", _opts.colorid);
          return false;
        }
      }

      const cv::Size computedCanvasSize = computeCanvasSize(srcSize);
      const cv::Size unscaledCanvasSize(std::max(_canvasSize.width, computedCanvasSize.width),
          std::max(_canvasSize.height, computedCanvasSize.height));

      const cv::Size scaledCanvas = scaleSize(unscaledCanvasSize, _opts.scale);
      const int target_x = scaledCanvas.width / 2 - scaledFrameSize.width / 2;
      const int target_y = scaledCanvas.height / 2 - scaledFrameSize.height / 2;

      const int acc_type = CV_MAKETYPE(CV_32F, requred_acc_channels);
      const int cntr_type = CV_MAKETYPE(CV_32F, requred_cntr_channels);

      if ( _accumulator.size() != scaledCanvas || _accumulator.type() != acc_type ) {
        _accumulator.create(scaledCanvas, acc_type);
      }
      if ( _cntr.size() != scaledCanvas || _cntr.type() != cntr_type ) {
        _cntr.create(scaledCanvas, cntr_type);
      }
      _accumulator.setTo(cv::Scalar::all(0));
      _cntr.setTo(cv::Scalar::all(0));

      dstRoi = cv::Rect(target_x, target_y, scaledFrameSize.width, scaledFrameSize.height);
      dstIntersect = dstRoi;
      _last_bbox = dstRoi;
    }
    else {
      // Enforce consistency across frames within an active accumulation session
      if ( _accumulator.channels() != requred_acc_channels || _cntr.channels() != requred_cntr_channels ) {
        CF_ERROR("Frame format mismatch during accumulation: acc_ch=%d (req=%d), cntr_ch=%d (req=%d)",
            _accumulator.channels(), requred_acc_channels, _cntr.channels(), requred_cntr_channels);
        return false;
      }

      const int scaled_tl_x = cvRound(tl.x * scale_factor);
      const int scaled_tl_y = cvRound(tl.y * scale_factor);
      dstRoi = cv::Rect(scaled_tl_x, scaled_tl_y, scaledFrameSize.width, scaledFrameSize.height);
      maintainCanvasBoundaries(dstRoi, scaled_margin);

      const cv::Rect canvasRect(0, 0, _accumulator.cols, _accumulator.rows);
      dstIntersect = dstRoi & canvasRect;
      if ( dstIntersect.empty() ) {
        CF_ERROR("Bad Remapped image ROI: completely outside the canvas boundaries");
        return true; // ignore frame outside canvas
      }

      is_clipped = (dstIntersect != dstRoi);
      if ( !is_clipped ) {
        _last_bbox = dstRoi;
      }
    }

    if ( !is_clipped ) {
      acc_roi = _accumulator(_last_bbox);
      cntr_roi = _cntr(_last_bbox);
    }
  }

  // Handle boundary clipping if frame partially exceeds canvas
  if ( is_clipped ) {
    int sx0 = std::max(0, cvFloor((dstIntersect.x - dstRoi.x) / scale_factor));
    int sy0 = std::max(0, cvFloor((dstIntersect.y - dstRoi.y) / scale_factor));
    int sx1 = std::min(srcSize.width, cvCeil((dstIntersect.x + dstIntersect.width - dstRoi.x) / scale_factor));
    int sy1 = std::min(srcSize.height, cvCeil((dstIntersect.y + dstIntersect.height - dstRoi.y) / scale_factor));

    // Preserve 2x2 Bayer phase parity when cropping raw CFA source
    if ( _opts.method == CANVAS_CFA_DRIZZLE ) {
      sx0 = (sx0 + 1) & ~1;
      sy0 = (sy0 + 1) & ~1;
      sx1 &= ~1;
      sy1 &= ~1;
    }

    const cv::Rect srcClip(sx0, sy0, sx1 - sx0, sy1 - sy0);
    if ( srcClip.empty() ) {
      return true;
    }

    const cv::Size clippedScaledSize = scaleSize(srcClip.size(), _opts.scale);
    const cv::Rect clippedDst(dstRoi.x + cvRound(sx0 * scale_factor),
        dstRoi.y + cvRound(sy0 * scale_factor),
        clippedScaledSize.width,
        clippedScaledSize.height);

    if ( true ) {
      std::scoped_lock lock(_mtx);
      const cv::Rect canvasRect(0, 0, _accumulator.cols, _accumulator.rows);
      if ( (clippedDst & canvasRect) != clippedDst ) {
        CF_ERROR("Clipped ROI still exceeds canvas boundaries");
        return true;
      }

      _last_bbox = clippedDst;
      acc_roi = _accumulator(_last_bbox);
      cntr_roi = _cntr(_last_bbox);
    }

    src = src(srcClip);
    if ( !weights.empty() ) {
      weights = weights(srcClip);
    }
    if ( !rmap.empty() ) {
      rmap = rmap(srcClip) - cv::Scalar(float(srcClip.x), float(srcClip.y));
    }
  }

  // Unified accumulation path for both clipped and unclipped frames
  switch (_opts.method) {
    case CANVAS_CFA_DRIZZLE:
      if ( !cfa_drizzle_accumulate(src, weights, acc_roi, cntr_roi, rmap, _cfa_lut) ) {
        CF_ERROR("cfa_drizzle_accumulate() fails");
        return false;
      }
      break;

    case CANVAS_RGB_DRIZZLE:
      if ( !rgb_drizzle_accumulate(src, weights, acc_roi, cntr_roi, rmap) ) {
        CF_ERROR("rgb_drizzle_accumulate() fails");
        return false;
      }
      break;

    case CANVAS_INTERPOLATE: {
      cv::Mat remapped_img, remapped_w;
      const cv::Size targetSize = acc_roi.size();

      if ( rmap.empty() && src.size() == targetSize ) {
        remapped_img = src;
        remapped_w = weights;
      }
      else {
        const cv::Mat2f scaled_rmap = build_scaled_rmap(rmap, src.size(), targetSize);
        cv::remap(src, remapped_img, scaled_rmap, cv::noArray(), _opts.interpolate.interpolation, cv::BORDER_CONSTANT);

        if ( !weights.empty() ) {
          cv::remap(weights, remapped_w, scaled_rmap, cv::noArray(), cv::INTER_LINEAR, cv::BORDER_CONSTANT);
        }
        else if ( !rmap.empty() ) {
          // Generate validity mask so out-of-bounds BORDER_CONSTANT pixels get zero weight
          cv::remap(cv::Mat1b(src.size(), 255), remapped_w, scaled_rmap, cv::noArray(), cv::INTER_NEAREST, cv::BORDER_CONSTANT);
        }
      }

      if ( !weighted_average_update(remapped_img, remapped_w, acc_roi, cntr_roi) ) {
        CF_ERROR("weighted_average_update() fails");
        return false;
      }
      break;
    }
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
  synchronized([&]
  {
    local_accumulator = _accumulator;
    local_counter = _cntr;
    local_method = _opts.method;
    local_accumulated_frames = _accumulated_frames;
  });
  if( local_accumulated_frames < 1 || local_accumulator.empty() ) {
    return false;
  }
  const cv::Rect cbox(0, 0, local_accumulator.cols, local_accumulator.rows);
  const cv::Rect bbox = rbbox.empty() ? cbox : (rbbox & cbox);
  if( bbox.empty() ) {
    return false;
  }
  switch (local_method) {
    case CANVAS_CFA_DRIZZLE:
      if( !cfa_drizzle_compute(local_accumulator(bbox), local_counter(bbox), avg, mask, dscale, ddepth) ) {
        CF_ERROR("cfa_drizzle_compute() fails");
        return false;
      }
      return true;
    case CANVAS_RGB_DRIZZLE:
      if( !rgb_drizzle_compute(local_accumulator(bbox), local_counter(bbox), avg, mask, dscale, ddepth) ) {
        CF_ERROR("rgb_drizzle_compute() fails");
        return false;
      }
      return true;
    case CANVAS_INTERPOLATE:
      return weighted_average_compute(local_accumulator(bbox), local_counter(bbox), avg, mask, dscale, ddepth);
  }
  return false;
}
