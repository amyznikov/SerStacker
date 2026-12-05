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

enum DRIZZLE_METHOD {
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
  DRIZZLE_METHOD method = DRIZZLE_RGB;
  DRIZZLE_SCALE scale = DRIZZLE_SCALE_10x;
  double drop_size = 1.0;

  struct rgb_drizzle_options {
  } rgb;

  struct cfa_drizzle_options {
  } cfa;

  struct interpolate_options {
    cv::InterpolationFlags method = cv::INTER_LINEAR;
  } interpolate;
};

template<class RootObjectType>
static inline void ctlbind(c_ctlist<RootObjectType> & ctls, const c_ctlbind_context<RootObjectType,
    c_canvas_drizzle_options> & ctx)
{
  using S = c_canvas_drizzle_options;
  ctlbind(ctls, "Method:",  ctx(&S::method), "");
  ctlbind(ctls, "Scale:",  ctx(&S::scale), "");
  ctlbind(ctls, "Drop size:",  ctx(&S::drop_size), "");
  ctlbind(ctls, "interpolate:",  CTL_CONTEXT(ctx, interpolate.method), "");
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

  bool add(cv::InputArray src, cv::InputArray weights, cv::InputArray rmap);
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const;
  void clear();
  void release();

  static double getAccScale(DRIZZLE_SCALE scale);

  cv::Point scalePoint(const cv::Point & p) const;
  cv::Size scaleSize(const cv::Size & size) const;
  cv::Rect scaleRect(const cv::Rect & rc) const;
  cv::Rect unscaleRect(const cv::Rect & rc) const;

protected:
  void generate_cfa_lut();
  bool validateInput(cv::InputArray _src, cv::InputArray _weights, cv::InputArray _rmap,
      int & out_required_acc_channels, int & out_required_cntr_channels) const;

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
};


#endif /* __c_canvas_drizzle_h__ */
