/*
 * c_align_color_channels.cc
 *
 *  Created on: Jul 11, 2021
 *      Author: amyznikov
 *
 *  Use of ECC for color channels alignment in multi-channel images
 */

#include "c_align_color_channels.h"
#include "ecc2.h"
#include <core/proc/morphse.h>
#include <core/debug.h>

const c_image_transform::sptr & c_align_color_channels::computed_transform(int channel_index) const
{
  return _image_transforms[channel_index];
}

const c_image_transform::sptr  * c_align_color_channels::computed_transforms() const
{
  return _image_transforms;
}

IMAGE_MOTION_TYPE c_align_color_channels::estimated_motion_type() const
{
  return _estimated_motion_type;
}

void c_align_color_channels::clear_remaps()
{
  for ( int i = 0; i < 4; ++i ) {
    _remaps[i].release();
  }
}

void c_align_color_channels::clear_image_transforms()
{
  for ( int i = 0; i < 4; ++i ) {
    _image_transforms[i].reset();
    _remaps[i].release();
  }
}

bool c_align_color_channels::setImageTransforms(IMAGE_MOTION_TYPE motionType,
    const c_image_transform_params opts[4])
{
  clear_image_transforms();

  _estimated_motion_type = motionType;
  for( int i = 0; i < 4; ++i ) {
    if( opts[i].motionType == motionType && !opts[i].params.empty() ) {
      _image_transforms[i] = create_image_transform(opts[i]);
    }
  }

  return true;
}

void c_align_color_channels::remap(cv::InputArray src, cv::OutputArray dst,
    const c_align_color_channels_options & opts,
    int channel, int interpolation, int borderMode,
    const cv::Scalar & borderValue) const
{
  cv::remap(src, dst, _remaps[channel], cv::noArray(),
      interpolation,
      borderMode,
      borderValue);
}

bool c_align_color_channels::estimate(cv::InputArray _src, cv::InputArray _srcmask,
    int reference_channel_index,
    const c_align_color_channels_options & opts)
{
  const int cn = _src.channels();
  if( cn < 2 ) {
    CF_ERROR("Multi-channel image required for transform estimation");
    return false;
  }

  _last_image_size = cv::Size();

  if( reference_channel_index < 0 || reference_channel_index >= cn ) {
    reference_channel_index = cn / 2;
  }

  cv::Mat reference_channel, reference_mask;

  cv::extractChannel(_src, reference_channel, reference_channel_index);

  if ( _srcmask.channels() == 1 ) {
    if (_srcmask.depth() == CV_8U) {
      reference_mask  = _srcmask.getMat();
    }
    else {
      cv::compare(_srcmask, 0, reference_mask, cv::CMP_GT);
    }
  }
  else {
    cv::extractChannel(_srcmask, reference_mask, reference_channel_index);
    if (reference_mask.depth() != CV_8U) {
      cv::compare(reference_mask, 0, reference_mask, cv::CMP_GT);
    }
  }

  std::vector<cv::Mat> channels;
  std::vector<cv::Mat> masks(cn);
  cv::split(_src, channels);

  if( !_srcmask.empty() ) {
    if( _srcmask.channels() < 2 ) {
      for( int i = 0; i < cn; ++i ) {
        masks[i] = reference_mask;
      }
    }
    else if (_srcmask.depth() == CV_8U) {
        cv::split(_srcmask, masks);
    }
    else {
      cv::Mat binary_srcmask;
      cv::compare(_srcmask, 0, binary_srcmask, cv::CMP_GT);
      cv::split(binary_srcmask, masks);
    }
  }

  const cv::Vec2f Cref(reference_channel.cols / 2, reference_channel.rows / 2);

  _estimated_motion_type = opts.motion_type;

  clear_image_transforms();
  for( int i = 0; i < cn; ++i ) {
    if ( i != reference_channel_index ) {
      _image_transforms[i] = create_image_transform(opts.motion_type);
      _image_transforms[i]->set_reference_point(Cref);
    }
  }

  c_ecch ecch(opts.ecch);

  if( !ecch.set_reference_image(reference_channel, reference_mask) ) {
    CF_ERROR("ecc.set_reference_image() fails");
    return false;
  }

  for( int i = 0; i < cn; ++i ) {
    if( _image_transforms[i] ) {
      ecch.set_image_transform(_image_transforms[i].get());
      if( !ecch.align(channels[i], masks[i]) ) {
        CF_ERROR("ecc.align_to_reference(channel=%d) fails: iterations=%d eps=%g", i,
            ecch.num_iterations(),
            ecch.eps());
      }
    }
  }

  _last_image_size = _src.size();
  return true;
}

bool c_align_color_channels::update_remaps(cv::Size imageSize)
{
  if ( imageSize.empty() ) {
    imageSize = _last_image_size;
  }
  else {
    _last_image_size = imageSize;
  }

  if ( imageSize.empty() ) {
    CF_ERROR("Empty image size");
    clear_remaps();
    return false;
  }

  int num_nonzero_transfroms = 0;
  int num_updated = 0;
  for ( int i = 0; i < 4; ++i ) {
    if( !_image_transforms[i] ) {
      _remaps[i].release();
    }
    else {
      ++num_nonzero_transfroms;
      if ( _remaps[i].size() != imageSize ) {
        _image_transforms[i]->create_remap(imageSize, _remaps[i]);
        ++num_updated;
      }
    }
  }

  CF_DEBUG("num_nonzero_transfroms=%d num_updated=%d", num_nonzero_transfroms, num_updated);
  return true;
}


bool c_align_color_channels::apply(cv::InputArray _src, cv::InputArray _srcmask,
    const c_align_color_channels_options & opts,
    cv::OutputArray _dst, cv::OutputArray _dstmask)
{
  const int cn = _src.channels();
  const cv::Size imageSize = _src.size();

  if ( !update_remaps(imageSize) ) {
    CF_ERROR("update_remaps() fails");
    return false;
  }

  const int mask_depth = _srcmask.empty() ? CV_8U : _srcmask.depth();
  std::vector<cv::Mat> channels;
  cv::split(_src, channels);

  const bool is_realtime_mask = (_srcmask.empty() || mask_depth == CV_8U);

  if (is_realtime_mask) {
    // Case 1: fast path

    cv::Mat1b cumulative_mask;
    cv::Mat m2;

    cv::Mat srcm = _srcmask.empty() ? cv::Mat() : _srcmask.getMat();

    for( int i = 0; i < cn; ++i ) {

      if( _dst.needed() && _image_transforms[i] ) {
        remap(channels[i], channels[i], opts, i, opts.ecch.interpolation,
            opts.border_mode, opts.border_value[i]);
      }

      if( _dstmask.needed() && !srcm.empty() ) {
        cv::Mat current_m;
        if (srcm.channels() > 1) {
          cv::extractChannel(srcm, current_m, i);
        }
        else {
          current_m = srcm;
        }

        if (_image_transforms[i]) {
          remap(current_m, m2, opts, i, cv::INTER_NEAREST, cv::BORDER_CONSTANT, 0);
        }
        else {
          m2 = current_m;
        }

        if (cumulative_mask.empty() ) {
          cumulative_mask = std::move(m2);
        }
        else {
          cv::bitwise_and(cumulative_mask, m2, cumulative_mask);
        }
      }
    }

    if( _dstmask.needed() && srcm.empty() ) {
      if( _precomputed_frame_mask.size() != imageSize ) {
        cv::Mat1b total_edge(imageSize, (uchar) 255);
        cv::Mat1b tmp_remap;

        for( int k = 0; k < cn; ++k ) {
          if( _image_transforms[k] ) {
            remap(total_edge, tmp_remap, opts, k, cv::INTER_NEAREST, cv::BORDER_CONSTANT, 0);
            cv::bitwise_and(total_edge, tmp_remap, total_edge);
          }
        }
        _precomputed_frame_mask = std::move(total_edge);
      }
      cumulative_mask = _precomputed_frame_mask;
    }

    if( _dst.needed() ) {
      if( cn == 1 ) {
        _dst.move(channels[0]);
      }
      else {
        cv::merge(channels, _dst);
      }
    }

    if( _dstmask.needed() ) {
      if ( cumulative_mask.empty() ) {
        _srcmask.copyTo(_dstmask);
      }
      else {
        cv::erode(cumulative_mask, _dstmask, morphse33(), cv::Point(-1,-1), 1,
            cv::BORDER_REPLICATE);
      }
    }

  }
  else {
    // Case 2: slow path (map of CV_32F weights in srcmask)
    std::vector<cv::Mat> mask_channels;
    cv::Mat1b cumulative_edge_mask;

    cv::Mat srcm = _srcmask.getMat();
    const bool is_single_channel_mask = (srcm.channels() == 1);

    if( !is_single_channel_mask ) {
      cv::split(srcm, mask_channels);
    }

    if( _dynamic_dummy.size() != imageSize ) {
      _dynamic_dummy = cv::Mat1b(imageSize, uint8_t(255));
    }

    for( int i = 0; i < cn; ++i ) {
      if( _dst.needed() && _image_transforms[i] ) {
        remap(channels[i], channels[i], opts, i, opts.ecch.interpolation,
            opts.border_mode, opts.border_value[i]);
      }

      if( _dstmask.needed() ) {

        if( !is_single_channel_mask && _image_transforms[i] ) {
          const int interp = opts.ecch.interpolation;
          const int mask_interp = (interp == cv::INTER_NEAREST) ? cv::INTER_NEAREST : cv::INTER_LINEAR;
          remap(mask_channels[i], mask_channels[i], opts, i, mask_interp, cv::BORDER_CONSTANT, 0);
        }

        cv::Mat m2;
        if( !_image_transforms[i] ) {
          m2 = _dynamic_dummy;
        }
        else {
          remap(_dynamic_dummy, m2, opts, i, cv::INTER_NEAREST, cv::BORDER_CONSTANT, 0);
        }

        if( cumulative_edge_mask.empty() ) {
          cumulative_edge_mask = std::move(m2);
        }
        else {
          cv::bitwise_and(cumulative_edge_mask, m2, cumulative_edge_mask);
        }
      }
    }

    if( _dst.needed() ) {
      if( cn == 1 ) {
        _dst.move(channels[0]);
      }
      else {
        cv::merge(channels, _dst);
      }
    }

    if( _dstmask.needed() ) {
      cv::Mat b, w;

      if( is_single_channel_mask ) {
        w = srcm;
      }
      else {
        cv::merge(mask_channels, w);
      }

      cv::erode(cumulative_edge_mask, b, morphse33(), cv::Point(-1, -1), 1,
          cv::BORDER_REPLICATE);

      _dstmask.assign(cv::Mat::zeros(imageSize, _srcmask.type()));
      w.copyTo(_dstmask, b);
    }
  }

  return true;
}

bool serialize_align_color_channels_options(c_config_setting section, bool save, c_align_color_channels_options & opts)
{
  SERIALIZE_OPTION(section, save, opts, motion_type);
  SERIALIZE_OPTION(section, save, opts, border_mode);
  SERIALIZE_OPTION(section, save, opts, border_value);
  SERIALIZE_OPTION(section, save, opts, normalization_level);
  if ( auto grp = SERIALIZE_GROUP(section, save, "ecch") ) {
    serialize_ecch_options(grp, save, opts.ecch);
  }
  return true;
}
