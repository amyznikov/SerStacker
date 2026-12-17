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

    const auto & transforms = _algorithm.computed_transforms();
    for ( int i = 0, n = transforms.size(); i < n; ++i ) {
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
  // TODO: check if it is lock-safe
  unpublish_uv();
}

void c_align_color_channels_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
  ctlbind(ctls, "Reference channel:", CTL_CONTEXT(ctx, referenceChannel), "");
  base::getcontrols(ctls, ctx);

  ctlbind(ctls, "border_mode", CTL_CONTEXT(ctx, _opts.border_mode), "");
  ctlbind(ctls, "border_value", CTL_CONTEXT(ctx, _opts.border_value), "");

  ctlbind(ctls, "Estimate", CTL_CONTEXT(ctx, estimate), "");
  ctlbind_expandable_group(ctls, "Estimate", "Algorithm parameters");
    ctlbind(ctls, "motion_type", CTL_CONTEXT(ctx, _opts.motion_type), "");
    ctlbind(ctls, "normalization_level", CTL_CONTEXT(ctx, _opts.normalization_level), "");
    ctlbind(ctls, CTL_CONTEXT(ctx, _opts.ecch));
  ctlbind_end_group(ctls);

  ctlbind_menu_button(ctls, "Transform...", ctx);
  ctlbind_item(ctls, "Copy transform parameters to clipboard", ctx, &this_class::copy_transfrom_parameters_to_clipboard);
  ctlbind_item(ctls, "Paste transform parameters from clipboard", ctx, &this_class::paste_transfrom_parameters_from_clipboard);
  ctlbind_item(ctls, "Publish UV maps to blackboard", ctx, &this_class::publish_uv);
  ctlbind_item(ctls, "UnPublish UV maps", ctx, &this_class::unpublish_uv);

}

bool c_align_color_channels_routine::serialize(c_config_setting settings, bool save)
{
  if( base::serialize(settings, save) ) {
    SERIALIZE_OPTION(settings, save, *this, referenceChannel);
    SERIALIZE_OPTION(settings, save, *this, estimate);
    serialize_align_color_channels_options(settings, save, _opts);
    serialize_transfrom_parameters(settings, save, _algorithm, _opts.motion_type);
    return true;
  }
  return false;
}

bool c_align_color_channels_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
{
  if( estimate || _algorithm.estimated_motion_type() != _opts.motion_type ) {
    const bool fOk = _algorithm.estimate(image, _ignore_mask ? cv::noArray() : mask, referenceChannel, _opts);
    if ( !fOk ) {
      CF_ERROR("_algorithm.align() fails");
      return false;
    }
  }
  return _algorithm.apply(image, _ignore_mask ? cv::noArray() : mask, _opts, image, mask);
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

bool c_align_color_channels_routine::publish_uv()
{
  const std::vector<cv::Mat2f> & rmaps = _algorithm.rmaps();
  if ( rmaps.empty() ) {
    // TODO: consider use-case what to do
    CF_WARNING("rmaps array is empty, use 'Estimate' checkbox first");
  }
  else {
    c_color_align_uv_maps::sptr data(new c_color_align_uv_maps());

    data->reference_channel = this->referenceChannel;

    int num_non_empty = 0;

    for ( int c = 0, cn = (int)rmaps.size(); c < cn; ++c ) {
      if ( !rmaps[c].empty() && rmap2uv(rmaps[c], data->uv[c]) ) {
        ++num_non_empty;

        double minv = 0, maxv = 0;
        cv::minMaxLoc(data->uv[c], &minv, &maxv);
        CF_DEBUG("uv[c=%d]: minv=%g maxv=%g", c, minv, maxv);
      }
    }

    if( num_non_empty < 1 ) {
      CF_DEBUG("rmaps.size=%u num_non_empty=%d", rmaps.size(), num_non_empty);
    }
    else if( !blackboard_push(data, c_color_align_uv_maps_default_blackboard_key,
        "c_align_color_channels_routine", "test") ) {
      CF_ERROR("blackboard_push() fails");
    }
    else {
      CF_DEBUG("blackboard_push() OK: rmaps.size=%u num_non_empty=%d", rmaps.size(), num_non_empty);
    }
  }

  // Returned boolean flag indicates that plugin GUI controls not need to be refreshed
  return false;
}

bool c_align_color_channels_routine::unpublish_uv()
{
  c_blackboard::remove(c_color_align_uv_maps_default_blackboard_key);
  // Returned boolean flag indicates that plugin GUI controls not need to be refreshed
  return false;
}
