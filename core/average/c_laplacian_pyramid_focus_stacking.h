/*
 * c_laplacian_pyramid_focus_stacking.h
 *
 *  Created on: Dec 15, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_laplacian_pyramid_focus_stacking_h__
#define __c_laplacian_pyramid_focus_stacking_h__

#include <opencv2/opencv.hpp>
#include <core/ctrlbind/ctrlbind.h>
#include "scaled_remap.h"

enum LAPLACIAN_PYRAMID_FOCUS_STACKING_FUSING_POLICY
{
  LAPLACIAN_PYRAMID_FOCUS_STACKING_SELECT_MAX_ENERGY,
  LAPLACIAN_PYRAMID_FOCUS_STACKING_WEIGHTED_AVERAGE
};

struct c_laplacian_pyramid_focus_stacking_options
{
  DRIZZLE_SCALE drizzleScale = DRIZZLE_SCALE_10x;
  LAPLACIAN_PYRAMID_FOCUS_STACKING_FUSING_POLICY fusingPolicy = LAPLACIAN_PYRAMID_FOCUS_STACKING_SELECT_MAX_ENERGY;
  double ksigma = 0;
  int kradius = 0;
  bool inpaint_mask_holes = true;
  bool avgchannels = true;
};

template<class RootObjectType>
static inline void ctlbind(c_ctlist<RootObjectType> & ctls, const c_ctlbind_context<RootObjectType,
    c_laplacian_pyramid_focus_stacking_options> & ctx)
{
  using S = c_laplacian_pyramid_focus_stacking_options;
  ctlbind(ctls, "Drizzle Scale:",  ctx(&S::drizzleScale), "");
  ctlbind(ctls, "Fusing Policy:",  ctx(&S::fusingPolicy), "");
  ctlbind(ctls, "kradius:",  ctx(&S::kradius), "");
  ctlbind(ctls, "ksigma:",  ctx(&S::ksigma), "");
  ctlbind(ctls, "inpaint mask:",  ctx(&S::inpaint_mask_holes), "");
  ctlbind(ctls, "avgchannels:",  ctx(&S::avgchannels), "");

  ctlbind_expandable_group(ctls, "Tracking mode options...", [&, ctx = CTL_CONTEXT(ctx, trackingMode)]() {
    ctlbind(ctls, "Canvas Size:",  CTL_CONTEXT(ctx, canvasSize),
        "Specify unscaled canvas (accumulator) size in pixels");
  });

  ctlbind_expandable_group(ctls, "Mosaic mode options...", [&, ctx = CTL_CONTEXT(ctx, mosaicMode)]() {
    ctlbind(ctls, "Canvas Size:",  CTL_CONTEXT(ctx, canvasSize),
        "Specify unscaled canvas (accumulator) size in pixels");
  });

}

bool serialize_laplacian_pyramid_focus_stacking_options(c_config_setting section, bool save,
    c_laplacian_pyramid_focus_stacking_options & opts);

inline bool save_settings(c_config_setting section, const c_laplacian_pyramid_focus_stacking_options & opts)
{
  return serialize_laplacian_pyramid_focus_stacking_options(section, true,
      const_cast<c_laplacian_pyramid_focus_stacking_options& >(opts));
}

inline bool load_settings(c_config_setting section, c_laplacian_pyramid_focus_stacking_options * opts)
{
  return serialize_laplacian_pyramid_focus_stacking_options(section, false, *opts);
}

class c_laplacian_pyramid_focus_stacking
{
public:
  typedef c_laplacian_pyramid_focus_stacking this_class;
  typedef std::shared_ptr<this_class> sptr;

  c_laplacian_pyramid_focus_stacking() = default;
  c_laplacian_pyramid_focus_stacking(const c_laplacian_pyramid_focus_stacking_options & opts);

  bool add(cv::InputArray src, cv::InputArray mask = cv::noArray());
  bool add(cv::InputArray src, cv::InputArray weights, cv::InputArray rmap, const cv::Point & tl = cv::Point());
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const;
  void clear();

  int accumulated_frames() const
  {
    return _accumulated_frames;
  }

  cv::Size accumulator_size() const
  {
    return _accp.empty() ? cv::Size() : _accp.front().size();
  }

  cv::Mat accumulator() const
  {
    return _accp.empty() ? cv::Mat() : _accp.front();
  }

  cv::Mat counter() const
  {
    return _cntrp.empty() ? cv::Mat() : _cntrp.front();
  }

protected:
  c_laplacian_pyramid_focus_stacking_options _opts;
  std::vector<cv::Mat> _accp;
  std::vector<cv::Mat> _cntrp;
  cv::Mat _remapped_src, _remapped_mask;
  cv::Mat2f _rmap;
  cv::Mat1f G;
  int _accumulated_frames = 0;
};



#endif /* __c_laplacian_pyramid_focus_stacking_h__ */
