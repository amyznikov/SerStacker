/*
 * c_frame_accumulation.h
 *
 *  Created on: Feb 14, 2021
 *      Author: amyznikov
 */

#ifndef __c_frame_stacking_h__
#define __c_frame_stacking_h__

#include <opencv2/opencv.hpp>
#include <core/io/debayer.h>
#include <core/ctrlbind/ctrlbind.h>
#include "c_canvas_drizzle.h"
#include "c_laplacian_pyramid_focus_stacking.h"

enum FRAME_ACCUMULATION_METHOD {
  FRAME_ACCUMULATION_CANVAS_DRIZZLE,        // use c_canvas_drizzle
  FRAME_ACCUMULATION_LAPLACIAN_FOCUS_STACKING  // use c_laplacian_pyramid_focus_stacking
 };

struct c_frame_accumulation_options
{
  FRAME_ACCUMULATION_METHOD method = FRAME_ACCUMULATION_CANVAS_DRIZZLE;
  c_canvas_drizzle_options drizzle;
  c_laplacian_pyramid_focus_stacking_options laplacian_focus_stacking;
};

template<class RootObjectType>
static inline void ctlbind(c_ctlist<RootObjectType> & ctls, const c_ctlbind_context<RootObjectType,
    c_frame_accumulation_options> & ctx)
{
  using S = c_frame_accumulation_options;
  ctlbind(ctls, "Acc Method:",  ctx(&S::method), "");

  ctlbind_expandable_group(ctls, "Canvas drizzle", [&, ctx = CTL_CONTEXT(ctx, drizzle)]() {
    ctlbind(ctls, ctx);
  });
  ctlbind_expandable_group(ctls, "Laplacian Focus Stacking", [&, ctx = CTL_CONTEXT(ctx, laplacian_focus_stacking)]() {
    ctlbind(ctls, ctx);
  });
}

bool serialize_frame_accumulation_options(c_config_setting section, bool save,
    c_frame_accumulation_options & opts);

inline bool save_settings(c_config_setting section, const c_frame_accumulation_options & opts)
{
  return serialize_frame_accumulation_options(section, true,
      const_cast<c_frame_accumulation_options& >(opts));
}

inline bool load_settings(c_config_setting section, c_frame_accumulation_options * opts)
{
  return serialize_frame_accumulation_options(section, false, *opts);
}


class c_frame_accumulation
{
public:
  typedef c_frame_accumulation this_class;
  typedef std::shared_ptr<this_class> sptr;

  virtual ~c_frame_accumulation() = default;

  virtual bool istracking() const = 0;
  virtual DRIZZLE_METHOD method() const = 0;
  virtual void set_colorid(COLORID colorid) = 0;
  virtual void release() = 0;

  virtual bool add(cv::InputArray src, cv::InputArray mask, const cv::Mat2f cauv[] = nullptr) = 0;
  virtual bool add(cv::InputArray src, cv::InputArray mask, cv::InputArray rmap, const cv::Point & tl = cv::Point(), const cv::Mat2f cauv[] = nullptr) = 0;
  virtual bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const = 0;
  virtual bool get_reference_crop(cv::OutputArray avg, cv::OutputArray mask, cv::Rect & outBbox) const = 0;
  virtual void clear() = 0;

  virtual cv::Size accumulator_size() const = 0;
  virtual cv::Mat accumulator() const = 0;
  virtual cv::Mat counter() const = 0;
  virtual int accumulated_frames() const = 0;


};


class c_canvas_drizzle_frame_accumulation :
    public c_frame_accumulation
{
public:
  typedef c_canvas_drizzle_frame_accumulation this_class;
  typedef c_frame_accumulation base;
  typedef std::shared_ptr<this_class> sptr;

  c_canvas_drizzle_frame_accumulation() = default;
  c_canvas_drizzle_frame_accumulation(const c_canvas_drizzle_options & opts) :
    _canvas(opts)
  {
  }

  bool istracking() const final
  {
    return _canvas.opts().canvasMode == CANVAS_MODE_TRACKING;
  }

  DRIZZLE_METHOD method() const final
  {
    return _canvas.method();
  }

  void set_colorid(COLORID colorid) final
  {
    _canvas.set_colorid(colorid);
  }

  void release() final
  {
    _canvas.release();
  }

  bool add(cv::InputArray src, cv::InputArray mask, const cv::Mat2f cauv[]) final
  {
    return _canvas.add(src, mask, cv::noArray(), cv::Point(0,0), cauv);
  }

  bool add(cv::InputArray src, cv::InputArray mask, cv::InputArray rmap, const cv::Point & tl, const cv::Mat2f cauv[]) final
  {
    return _canvas.add(src, mask, rmap, tl, cauv);
  }

  bool compute(cv::OutputArray avg, cv::OutputArray mask, double dscale, int ddepth) const final
  {
    return _canvas.compute(avg, mask, dscale, ddepth);
  }

  bool get_reference_crop(cv::OutputArray avg, cv::OutputArray mask, cv::Rect & outBbox) const final
  {
    return _canvas.getReferenceCrop(avg, mask, outBbox);
  }

  void clear() final
  {
    return _canvas.clear();
  }

  cv::Size accumulator_size() const final
  {
    return _canvas.accumulator_size();
  }

  cv::Mat accumulator() const final
  {
    return _canvas.accumulator();
  }

  cv::Mat counter() const final
  {
    return _canvas.counter();
  }

  int accumulated_frames() const final
  {
    return _canvas.accumulated_frames();
  }

protected:
  c_canvas_drizzle _canvas;
};

class c_laplacian_focus_stacking_frame_accumulation :
    public c_frame_accumulation
{
public:
  typedef c_laplacian_focus_stacking_frame_accumulation this_class;
  typedef c_frame_accumulation base;
  typedef std::shared_ptr<this_class> sptr;

  c_laplacian_focus_stacking_frame_accumulation() = default;
  c_laplacian_focus_stacking_frame_accumulation(const c_laplacian_pyramid_focus_stacking_options & opts) :
    _canvas(opts)
  {
  }

  bool istracking() const final
  {
    return false;
  }

  DRIZZLE_METHOD method() const final
  {
    return DRIZZLE_INTERPOLATE_LINEAR;
  }

  void set_colorid(COLORID /*colorid*/) final
  {
  }

  void release() final
  {
    _canvas.clear();
  }

  bool add(cv::InputArray src, cv::InputArray mask, const cv::Mat2f cauv[]) final
  {
    return _canvas.add(src, mask, cauv);
  }

  bool add(cv::InputArray src, cv::InputArray mask, cv::InputArray rmap, const cv::Point & tl, const cv::Mat2f cauv[]) final
  {
    return _canvas.add(src, mask, rmap, tl, cauv);
  }

  bool compute(cv::OutputArray avg, cv::OutputArray mask, double dscale, int ddepth) const final
  {
    return _canvas.compute(avg, mask, dscale, ddepth);
  }

  bool get_reference_crop(cv::OutputArray avg, cv::OutputArray mask, cv::Rect & outBbox) const final
  {
    const bool fOK = _canvas.compute(avg, mask);
    outBbox = fOK ? cv::Rect(0, 0, avg.cols(), avg.rows()) : cv::Rect();
    return fOK;
  }

  void clear() final
  {
    return _canvas.clear();
  }

  cv::Size accumulator_size() const final
  {
    return _canvas.accumulator_size();
  }

  cv::Mat accumulator() const final
  {
    return _canvas.accumulator();
  }

  cv::Mat counter() const final
  {
    return _canvas.counter();
  }

  int accumulated_frames() const final
  {
    return _canvas.accumulated_frames();
  }

protected:
  c_laplacian_pyramid_focus_stacking _canvas;
};



c_frame_accumulation::sptr create_frame_accumulation(const c_frame_accumulation_options & opts);

/////////////////////////////////////////////////////////////////////

#endif /* __c_frame_stacking_h__ */
