/*
 * c_color_align_uv_maps.h
 *
 *  Created on: Dec 17, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_color_align_uv_maps_h__
#define __c_color_align_uv_maps_h__

#include <opencv2/opencv.hpp>
#include "c_blackboard.h"

#define c_color_align_uv_maps_default_blackboard_key "c_color_align_uv_maps"

struct c_color_align_uv_maps
{
  typedef c_color_align_uv_maps this_class;
  typedef std::shared_ptr<this_class> sptr;
  typedef std::shared_ptr<const this_class> csptr;
  static constexpr const char * SCHEMA = "ca_uv_offsets_v1";

  // Δ_c(u, v) = T_CA[c](u, v) - (u, v);
  // Empty for reference channel
  cv::Mat2f uv[4];
  int reference_channel = -1;
};


inline uint64_t blackboard_push(const c_color_align_uv_maps::sptr & data,
    const std::string & key, const std::string & source,
    const std::string & description = "")
{
  return c_blackboard::push(data, key, c_color_align_uv_maps::SCHEMA, source, description);
}

inline bool blackboard_pull(c_color_align_uv_maps::csptr & data, const std::string & key, uint64_t & revision,
    bool * out_updated = nullptr)
{
  return c_blackboard::pull(data, key, revision, c_color_align_uv_maps::SCHEMA, out_updated);
}

#endif /* __c_color_align_uv_maps_h__ */
