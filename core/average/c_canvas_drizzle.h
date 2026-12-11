/*
 * c_canvas_drizzle.h
 *
 *  Created on: Dec 4, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_canvas_drizzle_h__
#define __c_canvas_drizzle_h__

#include <opencv2/opencv.hpp>
#include <core/io/debayer.h>
#include <core/ctrlbind/ctrlbind.h>

enum CANVAS_MODE {
  CANVAS_MODE_FIXED,
  CANVAS_MODE_TRACKING,
  // CANVAS_MODE_MOSAIC,
};

enum DRIZZLE_METHOD {
  // using bilinear_splatting algo
  DRIZZLE_BILINEAR_SPLATTING,

  // using rgb_drizzle algo
  DRIZZLE_RGB,

  // using cfa_drizzle algo
  DRIZZLE_CFA,

  // using weighted_average algo, will remap src image before adding to acc
  DRIZZLE_INTERPOLATE_LINEAR,
  DRIZZLE_INTERPOLATE_CUBIC,
  DRIZZLE_INTERPOLATE_AREA,
  DRIZZLE_INTERPOLATE_LANCZOS4,
  DRIZZLE_INTERPOLATE_NEAREST,
};

enum DRIZZLE_SCALE
{
  DRIZZLE_SCALE_10x = 1,
  DRIZZLE_SCALE_15x = 2,
  DRIZZLE_SCALE_20x = 3,
  DRIZZLE_SCALE_30x = 4,
  DRIZZLE_SCALE_40x = 5,
};

struct c_canvas_drizzle_options {
  CANVAS_MODE canvasMode = CANVAS_MODE_FIXED;
  DRIZZLE_METHOD drizzleMethod = DRIZZLE_RGB;
  DRIZZLE_SCALE drizzleScale = DRIZZLE_SCALE_10x;
  double dropSize = 1.0;

  //
  // Canvas options
  //

  struct fixed_mode_options {
    // no options at this moment
  } fixedMode;

  struct tracking_mode_options {
    static constexpr int FRAME_MARGIN = 32;
    cv::Size canvasSize;
  } trackingMode;

  struct mosaic_mode_options {
    static constexpr int FRAME_MARGIN = 32;
    cv::Size canvasSize;
  } mosaicMode;

  //
  // Drizzle options
  //

  struct bilinear_splatting_options {
    // no options at this moment
  } bilinear_splatting;

  struct rgb_drizzle_options {
    // no options at this moment
  } rgb;

  struct cfa_drizzle_options {
    // no options at this moment
  } cfa;

  struct interpolate_options {
    // no options at this moment
  } interpolate;

};

template<class RootObjectType>
static inline void ctlbind(c_ctlist<RootObjectType> & ctls, const c_ctlbind_context<RootObjectType,
    c_canvas_drizzle_options> & ctx)
{
  using S = c_canvas_drizzle_options;
  ctlbind(ctls, "Canvas Mode:",  ctx(&S::canvasMode), "");
  ctlbind(ctls, "Drizzle Method:",  ctx(&S::drizzleMethod), "");
  ctlbind(ctls, "Drizzle Scale:",  ctx(&S::drizzleScale), "");
  ctlbind(ctls, "Drop size:",  ctx(&S::dropSize), "");

  ctlbind_expandable_group(ctls, "Tracking mode options...", [&, ctx = CTL_CONTEXT(ctx, trackingMode)]() {
    ctlbind(ctls, "Canvas Size:",  CTL_CONTEXT(ctx, canvasSize),
        "Specify unscaled canvas (accumulator) size in pixels");
  });

  ctlbind_expandable_group(ctls, "Mosaic mode options...", [&, ctx = CTL_CONTEXT(ctx, mosaicMode)]() {
    ctlbind(ctls, "Canvas Size:",  CTL_CONTEXT(ctx, canvasSize),
        "Specify unscaled canvas (accumulator) size in pixels");
  });

}

bool serialize_canvas_drizzle_options(c_config_setting section, bool save,
    c_canvas_drizzle_options & opts);

inline bool save_settings(c_config_setting section, const c_canvas_drizzle_options & opts)
{
  return serialize_canvas_drizzle_options(section, true,
      const_cast<c_canvas_drizzle_options& >(opts));
}

inline bool load_settings(c_config_setting section, c_canvas_drizzle_options * opts)
{
  return serialize_canvas_drizzle_options(section, false, *opts);
}

class c_canvas_drizzle
{
public:
  typedef c_canvas_drizzle this_class;
  typedef std::shared_ptr<this_class> ptr;

  enum CFA_COLORID {
    CFA_COLOR_B = 0,
    CFA_COLOR_G = 1,
    CFA_COLOR_R = 2,
  };

  c_canvas_drizzle() = default;

  c_canvas_drizzle(const c_canvas_drizzle_options & opts, COLORID colorid = COLORID_UNKNOWN) :
      _opts(opts), _colorid(colorid)
  {
    generate_cfa_lut();
  }

  bool setup(const c_canvas_drizzle_options & opts)
  {
    _opts = opts;
    clear();
    return true;
  }

  const c_canvas_drizzle_options & opts() const
  {
    return _opts;
  }

  CANVAS_MODE mode() const
  {
    return _opts.canvasMode;
  }

  DRIZZLE_METHOD method() const
  {
    return _opts.drizzleMethod;
  }

  void set_colorid(COLORID colorid)
  {
    if( _colorid != colorid ) {
      _colorid = colorid;
      generate_cfa_lut();
    }
  }

  COLORID colorid() const
  {
    return _colorid;
  }

  int accumulated_frames() const
  {
    return _accumulated_frames;
  }

  cv::Size accumulator_size() const
  {
    return _acc.size();
  }

  const cv::Mat & accumulator() const
  {
    return _acc;
  }

  const cv::Mat & counter() const
  {
    return _cntr;
  }

  bool add(cv::InputArray src, cv::InputArray weights, cv::InputArray rmap, const cv::Point & tl = cv::Point());
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const;
  bool getReferenceCrop(cv::OutputArray avg, cv::OutputArray mask, cv::Rect & outBbox) const;

  void clear();
  void release();

  static double getAccScale(DRIZZLE_SCALE scale);
  static int getGridStep(DRIZZLE_SCALE scale);

  int scaleMargin(int v) const;
  cv::Point scalePoint(const cv::Point & p) const;
  cv::Size scaleSize(const cv::Size & size) const;
  cv::Rect scaleRect(const cv::Rect & rc) const;
  cv::Rect unscaleRect(const cv::Rect & rc) const;
  cv::Size unscaleSize(const cv::Size & size) const;

  cv::Size computeRequiredAccSize(const cv::Size & unscaledInputFramesize) const;

protected:
  void generate_cfa_lut();
  bool validateInput(cv::InputArray _src, cv::InputArray _weights, cv::InputArray _rmap,
      int & out_required_acc_channels, int & out_required_cntr_channels) const;

  void maintainCanvasBoundaries(cv::Rect & accbox);

  bool compute_internal(const cv::Mat & acc, const cv::Mat & cntr,
      cv::OutputArray avg, cv::OutputArray mask,
      double dscale = 1.0, int ddepth = -1) const;

  template<typename Fn>
  inline auto synchronized(Fn && fn) const
  {
    std::scoped_lock lock(_mtx);
    if constexpr ( std::is_void_v<std::invoke_result_t<Fn>> ) {
      std::forward<Fn>(fn)();
    }
    else {
      return std::forward<Fn>(fn)();
    }
  }

protected:
  c_canvas_drizzle_options _opts;
  int _cfa_lut[2][2] = {{0}};
  mutable std::mutex _mtx;
  cv::Mat _acc, _cntr;
  cv::Mat2f _rmap;
  COLORID _colorid = COLORID_UNKNOWN;
  int _accumulated_frames = 0;
  cv::Rect _lastAccBox;
};


#endif /* __c_canvas_drizzle_h__ */
