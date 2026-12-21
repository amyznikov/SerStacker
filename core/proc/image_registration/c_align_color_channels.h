/*
 * c_align_color_channels.h
 *
 *  Created on: Jul 11, 2021
 *      Author: amyznikov
 *
 *  Use of ECC for color channels alignment in multi-channel images
 */

#pragma once
#ifndef __align_channels_h__
#define __align_channels_h__

#include <core/ctrlbind/ctrlbind.h>
#include "image_transform.h"
#include "ecc2.h"


struct c_align_color_channels_options
{
  IMAGE_MOTION_TYPE motion_type = IMAGE_MOTION_TRANSLATION;
  enum ECC_BORDER_MODE border_mode = ECC_BORDER_REPLICATE;
  cv::Scalar border_value = cv::Scalar();
  int normalization_level = 3;
  c_ecch_options ecch;
};


bool serialize_align_color_channels_options(c_config_setting section, bool save,
    c_align_color_channels_options & opts);

inline bool save_settings(c_config_setting section, const c_align_color_channels_options & opts)
{
  return serialize_align_color_channels_options(section, true,
      const_cast<c_align_color_channels_options & >(opts));
}

inline bool load_settings(c_config_setting section, c_align_color_channels_options * opts)
{
  return serialize_align_color_channels_options(section, false, *opts);
}

/**
 *  Use of ECCH for color channels alignment in multi-channel images
 *  */
class c_align_color_channels
{
public:
  typedef c_align_color_channels this_class;

  const c_image_transform::sptr & computed_transform(int channel_index) const;
  const c_image_transform::sptr  * computed_transforms() const;
  IMAGE_MOTION_TYPE estimated_motion_type() const;

  bool estimate(cv::InputArray src, cv::InputArray srcmask,
      int reference_channel_index,
      const c_align_color_channels_options & opts);

  bool apply(cv::InputArray src, cv::InputArray srcmask,
      const c_align_color_channels_options & opts,
      cv::OutputArray dst, cv::OutputArray dstmask);

  bool setImageTransforms(IMAGE_MOTION_TYPE motionType,
      const c_image_transform_params opts[4]);

  const cv::Mat2f * rmaps() const
  {
    return _remaps;
  }

  cv::Size last_image_size() const
  {
    return _last_image_size;
  }

  bool update_remaps(cv::Size imageSize = cv::Size());

protected:
  void clear_remaps();
  void clear_image_transforms();
  void remap(cv::InputArray src, cv::OutputArray dst,
      const c_align_color_channels_options & opts,
      int channel, int interpolation, int borderMode = cv::BORDER_CONSTANT,
      const cv::Scalar & borderValue = cv::Scalar()) const;

protected:
  c_image_transform::sptr _image_transforms[4];
  cv::Mat2f _remaps[4];
  cv::Mat1b _precomputed_frame_mask;
  cv::Mat1b _dynamic_dummy;
  cv::Size _last_image_size;

  IMAGE_MOTION_TYPE _estimated_motion_type = IMAGE_MOTION_UNKNOWN;
};



#endif /* __align_channels_h__ */
