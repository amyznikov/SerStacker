/*
 * c_align_color_channels_routine.cc
 *
 *  Created on: Jul 30, 2021
 *      Author: amyznikov
 */

#include "c_align_color_channels_routine.h"
#include <core/proc/pixtype.h>
#include <core/proc/reduce_channels.h>
#include <core/proc/run-loop.h>
#include <core/proc/blackboard/c_color_align_uv_maps.h>

static bool rmap2uv(cv::InputArray _rmap, cv::OutputArray _uv)
{
  if ( _rmap.empty() ) {
    _uv.release();
    return true;
  }

  if ( _rmap.type() != CV_32FC2 ) {
    CF_ERROR("APP BUG: bad _rmap.type()=%d. Must be CV_32FC2", _rmap.type());
    return false;
  }

  if ( _uv.fixedType() && _uv.type() != CV_32FC2 ) {
    CF_ERROR("APP BUG: bad fixed _uv.type()=%d. Must be CV_32FC2", _uv.type());
    return false;
  }

  const cv::Mat2f rmap = _rmap.getMat();
  cv::Mat2f uv = createOutOfPlaceSameSize(_rmap, _uv, CV_32FC2);

  const int rows = rmap.rows;
  const int cols = rmap.cols;

  const uint8_t * const rmap_base = rmap.ptr();
  const size_t rmap_stride = rmap.step;

  uint8_t * const uv_base = uv.ptr();
  const size_t uv_stride = uv.step;

  parallel_for(0, rows, [=](const auto & range) {
    for ( int y = rbegin(range); y < rend(range); ++y ) {
      const float * __restrict rmapp = (const float * )(rmap_base + y * rmap_stride);
      float * __restrict uvp = (float * )(uv_base + y * uv_stride);
      for ( int x = 0; x < cols; ++x, rmapp += 2, uvp += 2 ) {
        const float srcx = rmapp[0];
        const float srcy = rmapp[1];
        uvp[0] = srcx >= 0.f ? srcx - x : 0.f;
        uvp[1] = srcy >= 0.f ? srcy - y : 0.f;
      }
    }
  });

  assignOutOfPlace(_uv, uv);

  return true;
}


static void serialize_transfrom_parameters(c_config_setting settings, bool save,
    c_align_color_channels & _algorithm, IMAGE_MOTION_TYPE motion_type)
{
  if ( save ) {
    c_config_setting section3 = settings.add_list("transforms");

    const c_image_transform::sptr * transforms = _algorithm.computed_transforms();
    for ( int i = 0; i < 4; ++i ) {
      c_image_transform_params opts;
      if ( transforms[i] ) {
        get_image_transform_params(transforms[i], opts);
      }
      serialize_image_transform_opts(section3.add_element(CONFIG_TYPE_GROUP), save, opts);
    }
  }
  else {
    c_config_setting section3 = settings["transforms"];
    if ( section3.isList() ) {

      c_image_transform_params opts[4];

      for ( int i = 0, n = section3.length(); i < n; ++i ) {
        serialize_image_transform_opts(section3[i], save, opts[i]);
      }

      _algorithm.setImageTransforms(motion_type, opts);
    }
  }
}

c_align_color_channels_routine::~c_align_color_channels_routine()
{
  do_unpublish_uv();
}

void c_align_color_channels_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
  ctlbind(ctls, "Reference channel:", CTL_CONTEXT(ctx, referenceChannel), "");
  base::getcontrols(ctls, ctx);

  ctlbind(ctls, "border_mode", CTL_CONTEXT(ctx, _opts.border_mode), "");
  ctlbind(ctls, "border_value", CTL_CONTEXT(ctx, _opts.border_value), "");

  ctlbind(ctls, "Estimate", CTL_CONTEXT(ctx, _estimate), "");
  ctlbind(ctls, "Publish UV", ctx, &this_class::publish_uv, &this_class::set_publish_uv);

  ctlbind_expandable_group(ctls, "Estimate", "Algorithm parameters");
    ctlbind(ctls, "motion_type", CTL_CONTEXT(ctx, _opts.motion_type), "");
    ctlbind(ctls, "normalization_level", CTL_CONTEXT(ctx, _opts.normalization_level), "");
    ctlbind(ctls, CTL_CONTEXT(ctx, _opts.ecch));
  ctlbind_end_group(ctls);

  ctlbind_menu_button(ctls, "Transform...", ctx);
  ctlbind_item(ctls, "Copy transform parameters to clipboard", ctx, &this_class::copy_transfrom_parameters_to_clipboard);
  ctlbind_item(ctls, "Paste transform parameters from clipboard", ctx, &this_class::paste_transfrom_parameters_from_clipboard);
}

bool c_align_color_channels_routine::serialize(c_config_setting settings, bool save)
{
  if( base::serialize(settings, save) ) {
    SERIALIZE_OPTION(settings, save, *this, referenceChannel);
    SERIALIZE_OPTION(settings, save, *this, _estimate);
    serialize_align_color_channels_options(settings, save, _opts);
    serialize_transfrom_parameters(settings, save, _algorithm, _opts.motion_type);
    if ( !save ) {
      _reestimated =  true;
    }

    return true;
  }
  return false;
}

bool c_align_color_channels_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
{
  if( _estimate || _algorithm.estimated_motion_type() != _opts.motion_type ) {
    _reestimated = true;
    if ( !_algorithm.estimate(image, _ignore_mask ? cv::noArray() : mask, referenceChannel, _opts) ) {
      CF_ERROR("_algorithm.align() fails");
      return false;
    }
  }

  const bool fOk = _algorithm.apply(image, _ignore_mask ? cv::noArray() : mask, _opts, image, mask);
  if ( !fOk ) {
    CF_ERROR("_algorithm.apply() fails");
  }
  else if ( _reestimated && _publish_uv  ) {
    _reestimated = false;
    do_publish_uv();
  }

  return fOk;
}

bool c_align_color_channels_routine::copy_transfrom_parameters_to_clipboard()
{
  c_config cfg;
  c_config_setting root = cfg.root();

  c_config_setting section1 = root.add_group("c_align_color_channels");
  serialize_align_color_channels_options(section1.add_group("parameters"), true, _opts);
  serialize_transfrom_parameters(section1.add_list("transforms"), true, _algorithm, _opts.motion_type);

  ctlbind_copy_config_to_clipboard(cfg);

  return false;
}

bool c_align_color_channels_routine::paste_transfrom_parameters_from_clipboard()
{
  c_config cfg;
  if ( !ctlbind_paste_config_to_clipboard(cfg) ) {
    CF_ERROR("No c_config data in clipboard");
    return false;
  }

  c_config_setting root = cfg.root();
  c_config_setting section1 = root["c_align_color_channels"];
  if ( !section1.isGroup() ) {
    CF_ERROR("No c_align_color_channels group found in clipboard");
    return false;
  }

  c_config_setting section2 = section1["parameters"];
  if ( section2.isGroup() ) {
    serialize_align_color_channels_options(section2, false, _opts);
  }

  serialize_transfrom_parameters(section1["transforms"], false, _algorithm,
      _opts.motion_type);

  return true;
}

void c_align_color_channels_routine::do_publish_uv()
{
  const cv::Size lastSize = _algorithm.last_image_size();
  if( lastSize.empty() ) {
    CF_DEBUG("NOT PUSHING: lastSize=%dx%d", lastSize.width, lastSize.height);
    return;
  }

  const cv::Mat2f * rmaps = _algorithm.rmaps();
  int num_non_empty = 0;
  for ( int c = 0; c < 4; ++c ) {
    if ( !rmaps[c].empty() ) {
      ++num_non_empty;
    }
  }

  if( num_non_empty < 1 ) {
    CF_DEBUG("NOT PUSHING: num_non_empty=%d", num_non_empty);
    return;
  }


  c_color_align_uv_maps::sptr data(new c_color_align_uv_maps());

  data->reference_channel = this->referenceChannel;
  for ( int c = 0; c < 4; ++c ) {
    if ( !rmaps[c].empty() ) {
      rmap2uv(rmaps[c], data->uv[c]);
    }
  }

  if( !blackboard_push(data, c_color_align_uv_maps_default_blackboard_key,
      "c_align_color_channels_routine", "test") ) {
    CF_ERROR("blackboard_push() fails");
  }
  else {
    CF_DEBUG("PUBLISHED: num_non_empty=%d lastSize=%dx%d", num_non_empty,
        lastSize.width, lastSize.height);
  }
}

void c_align_color_channels_routine::do_unpublish_uv()
{
  c_blackboard::remove(c_color_align_uv_maps_default_blackboard_key);
}

void c_align_color_channels_routine::set_publish_uv(bool publish)
{
  if ( (_publish_uv = publish) ) {
    do_publish_uv();
  }
  else {
    do_unpublish_uv();
    CF_DEBUG("UNPUBLISHED");
  }
}

bool c_align_color_channels_routine::publish_uv() const
{
  return _publish_uv;
}
