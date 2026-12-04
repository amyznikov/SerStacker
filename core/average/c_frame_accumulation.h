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

class c_frame_accumulation
{
public:
  typedef c_frame_accumulation this_class;
  typedef std::shared_ptr<this_class> ptr;

  virtual ~c_frame_accumulation() = default;

  virtual bool add(cv::InputArray src, cv::InputArray mask = cv::noArray()) = 0;
  virtual bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const = 0;
  virtual bool reinitialize(cv::InputArray src, cv::InputArray accw) = 0;
  virtual void clear() = 0;

  virtual cv::Size accumulator_size() const = 0;
  virtual cv::Mat get_accumulator() const = 0;
  virtual cv::Mat get_counter() const = 0;

  int accumulated_frames() const
  {
    return _accumulated_frames;
  }

protected:
  int _accumulated_frames = 0;
};

class c_weigthed_average :
    public c_frame_accumulation
{
public:
  typedef c_weigthed_average this_class;
  typedef c_frame_accumulation base;
  typedef std::shared_ptr<this_class> ptr;

  c_weigthed_average();

  bool add(cv::InputArray src, cv::InputArray weights = cv::noArray()) final;
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const final;
  bool reinitialize(cv::InputArray src, cv::InputArray accw) final;
  void clear() final;

  cv::Size accumulator_size() const final
  {
    return _accumulator.size();
  }

  cv::Mat get_accumulator() const final
  {
    return _accumulator;
  }

  cv::Mat get_counter() const final
  {
    return _weights;
  }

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
  mutable std::mutex _mtx;
  cv::Mat _accumulator;
  cv::Mat _weights;
};

class c_laplacian_pyramid_focus_stacking :
    public c_frame_accumulation
{
public:
  typedef c_laplacian_pyramid_focus_stacking this_class;
  typedef c_frame_accumulation base;
  typedef std::shared_ptr<this_class> ptr;

  enum fusing_policy {
    select_max_energy,
    weighted_average
  };

  struct options {
    enum fusing_policy fusing_policy = select_max_energy;
    bool inpaint_mask_holes = true;
    bool avgchannel = true;
    int kradius = 0;
    double ksigma = 0;
  };

  c_laplacian_pyramid_focus_stacking(const options & opts);

  bool add(cv::InputArray src, cv::InputArray mask = cv::noArray()) final;
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const final;
  bool reinitialize(cv::InputArray src, cv::InputArray accw) final;
  void clear() final;

  cv::Size accumulator_size() const final {
    return _image_size;
  }
  cv::Mat get_accumulator() const final {
    return acc[0];
  }
  cv::Mat get_counter() const final {
    return wwp[0];
  }

protected:
  static cv::Mat duplicate_channels(const cv::Mat & src, int cn);

protected:
  options _opts;
  std::vector<cv::Mat> acc;
  std::vector<cv::Mat> wwp;
  cv::Size _image_size;
  int _acctype = CV_32F;
  int _weightstype = CV_8U;
  cv::Mat1f G;
};

class c_canvas_average
{
public:
  typedef c_canvas_average this_class;
  typedef std::shared_ptr<this_class> ptr;

  static const int FRAME_MARGIN = 32;

  void setCanvasSize(const cv::Size & v)
  {
    clear();
    _canvasSize = v;
  }

  const cv::Size & canvasSize() const
  {
    return _canvasSize;
  }

  int accumulated_frames() const
  {
    return _accumulated_frames;
  }
  cv::Size accumulator_size() const
  {
    return _accumulator.size();
  }
  const cv::Mat & accumulator() const
  {
    return _accumulator;
  }
  const cv::Mat & counter() const
  {
    return _weights;
  }
  const cv::Rect & last_bbox() const
  {
    return _last_bbox;
  }

  /*
   * Add input frame to canvas. The rmap.size() must be equal to new_canvas_bbox.size().
   * */
  bool add(cv::InputArray remapped_current_image, cv::InputArray remapped_current_weights_or_mask,
      const cv::Point & tl = cv::Point(0,0));

  /*
   * Return fragment of canvas limited by requested rbbox or full canvas if rbbox is empty
   * */
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1,
      const cv::Rect & rbbox = cv::Rect()) const;

  /* Reset _accumulated_frames and maps to zero, not releasing memory */
  void reset();

  /* Release memory */
  void clear();

  static cv::Size computeCanvasSize(const cv::Size & inputFrameSize);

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

  const cv::Mat & get_accumulator() const
  {
    return _accumulator;
  }

  const cv::Mat & get_counter() const
  {
    return _weights;
  }

protected:
  void maintainCanvasBoundaries(cv::Rect & bbox);

protected:
  mutable std::mutex _mtx;
  cv::Mat _accumulator;
  cv::Mat _weights;
  cv::Rect _last_bbox;
  cv::Size _canvasSize;
  int _accumulated_frames = 0;
};

enum DRIZZLE_SCALE
{
  DRIZZLE_SCALE_10x = 1,
  DRIZZLE_SCALE_15x = 2,
  DRIZZLE_SCALE_20x = 3,
  DRIZZLE_SCALE_30x = 4,
  DRIZZLE_SCALE_40x = 5,
};

class c_cfa_drizzle :
    public c_frame_accumulation
{
public:
  typedef c_cfa_drizzle this_class;
  typedef c_frame_accumulation base;
  typedef std::shared_ptr<this_class> ptr;

  enum BAYER_COLOR_ID {
    BAYER_B = 0,
    BAYER_G = 1,
    BAYER_R = 2,
  };

  c_cfa_drizzle() = default;

  c_cfa_drizzle(DRIZZLE_SCALE scale = DRIZZLE_SCALE_10x, double drop_scale = 1.0) :
      _scale(scale), _drop_scale(drop_scale)
  {
  }

  void set_bayer_pattern(COLORID colorid)
  {
    _colorid = colorid;
    if ( _accumulated_frames > 0 ) {
      generate_cfa_lut();
    }
  }

  COLORID bayer_pattern() const
  {
    return _colorid;
  }

  void set_scale(DRIZZLE_SCALE v)
  {
    if ( _scale != v ) {
      clear();
      _scale = v;
    }
  }

  DRIZZLE_SCALE scale() const
  {
    return _scale;
  }

  void set_drop_scale(double v)
  {
    _drop_scale = v;
  }

  double drop_scale() const
  {
    return _drop_scale;
  }

  void set_remap(const cv::Mat2f & rmap)
  {
    _rmap = rmap;
  }

  const cv::Mat2f & remap() const
  {
    return _rmap;
  }

  cv::Size accumulator_size() const final
  {
    return _accumulator.size();
  }

  cv::Mat get_accumulator() const final
  {
    return _accumulator;
  }

  cv::Mat get_counter() const final
  {
    return _counter;
  }

  void clear() final
  {
    _accumulator.release();
    _counter.release();
    _rmap.release();
    _accumulated_frames = 0;
  }

  bool reinitialize(cv::InputArray src, cv::InputArray accw) final
  {
    return false;
  }

  bool add(cv::InputArray src, cv::InputArray weights = cv::noArray()) final;
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const final;

protected:
  void generate_cfa_lut();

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
  int _cfa_lut[2][2] = {{0}};
  mutable std::mutex _mtx;
  cv::Mat3f _accumulator;
  cv::Mat3f _counter;
  cv::Mat2f _rmap;
  double _drop_scale = 1.0;
  COLORID _colorid = COLORID_UNKNOWN;
  DRIZZLE_SCALE _scale = DRIZZLE_SCALE_10x;
};



class c_rgb_drizzle :
    public c_frame_accumulation
{
public:
  typedef c_rgb_drizzle this_class;
  typedef c_frame_accumulation base;
  typedef std::shared_ptr<this_class> ptr;

  c_rgb_drizzle() = default;

  c_rgb_drizzle(DRIZZLE_SCALE scale = DRIZZLE_SCALE_10x, double drop_scale = 1.0) :
      _scale(scale), _drop_scale(drop_scale)
  {
  }

  void set_scale(DRIZZLE_SCALE v)
  {
    if ( _scale != v ) {
      clear();
      _scale = v;
    }
  }

  DRIZZLE_SCALE scale() const
  {
    return _scale;
  }

  void set_drop_scale(double v)
  {
    _drop_scale = v;
  }

  double drop_scale() const
  {
    return _drop_scale;
  }

  void set_remap(const cv::Mat2f & rmap)
  {
    _rmap = rmap;
  }

  const cv::Mat2f & remap() const
  {
    return _rmap;
  }

  cv::Size accumulator_size() const final
  {
    return _accumulator.size();
  }

  cv::Mat get_accumulator() const final
  {
    return _accumulator;
  }

  cv::Mat get_counter() const final
  {
    return _counter;
  }

  void clear() final
  {
    _accumulator.release();
    _counter.release();
    _rmap.release();
    _accumulated_frames = 0;
  }

  bool reinitialize(cv::InputArray src, cv::InputArray accw) final
  {
    return false;
  }

  bool add(cv::InputArray src, cv::InputArray weights = cv::noArray()) final;
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const final;

protected:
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
  mutable std::mutex _mtx;
  cv::Mat _accumulator;
  cv::Mat _counter;
  cv::Mat2f _rmap;
  double _drop_scale = 1.0;
  DRIZZLE_SCALE _scale = DRIZZLE_SCALE_10x;
};


class c_wa_drizzle :
    public c_frame_accumulation
{
public:
  typedef c_wa_drizzle this_class;
  typedef c_frame_accumulation base;
  typedef std::shared_ptr<this_class> ptr;

  c_wa_drizzle() = default;

  c_wa_drizzle(DRIZZLE_SCALE scale = DRIZZLE_SCALE_10x, double drop_scale = 1.0) :
      _scale(scale), _drop_scale(drop_scale)
  {
  }

  void set_scale(DRIZZLE_SCALE v)
  {
    if ( _scale != v ) {
      clear();
      _scale = v;
    }
  }

  DRIZZLE_SCALE scale() const
  {
    return _scale;
  }

  void set_drop_scale(double v)
  {
    _drop_scale = v;
  }

  double drop_scale() const
  {
    return _drop_scale;
  }

  void set_remap(const cv::Mat2f & rmap)
  {
    _rmap = rmap;
  }

  const cv::Mat2f & remap() const
  {
    return _rmap;
  }

  cv::Size accumulator_size() const final
  {
    return _accumulator.size();
  }

  cv::Mat get_accumulator() const final
  {
    return _accumulator;
  }

  cv::Mat get_counter() const final
  {
    return _counter;
  }

  void clear() final
  {
    _accumulator.release();
    _counter.release();
    _rmap.release();
    _scaled_rmap.release();
    _accumulated_frames = 0;
  }

  bool reinitialize(cv::InputArray src, cv::InputArray accw) final
  {
    return false;
  }

  bool add(cv::InputArray src, cv::InputArray weights = cv::noArray()) final;
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const final;

protected:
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
  mutable std::mutex _mtx;
  cv::Mat _accumulator;
  cv::Mat _counter;
  cv::Mat2f _rmap, _scaled_rmap;
  double _drop_scale = 1.0;
  DRIZZLE_SCALE _scale = DRIZZLE_SCALE_10x;
};

/////////////////////////////////////////////////////////////////////

// FIXME: select automatically based on COLORID
enum CANVAS_DRIZZLE_METHOD {
  CANVAS_RGB_DRIZZLE, // using rgb_drizzle algo
  CANVAS_CFA_DRIZZLE, // using cfa_drizzle algo
  CANVAS_INTERPOLATE, // using weighted_average algo, require to remap src image before adding to acc
};


struct c_canvas_drizzle_options {
  cv::Size canvasSize;
  CANVAS_DRIZZLE_METHOD method = CANVAS_RGB_DRIZZLE;
  DRIZZLE_SCALE scale = DRIZZLE_SCALE_10x;

  struct rgb_drizzle_options {
  } rgb_drizzle;

  struct cfa_drizzle_options {
  } cfa_drizzle;

  struct interpolate_options {
    cv::InterpolationFlags interpolation = cv::INTER_LINEAR;
  } interpolate;
};

template<class RootObjectType>
static inline void ctlbind(c_ctlist<RootObjectType> & ctls, const c_ctlbind_context<RootObjectType,
    c_canvas_drizzle_options> & ctx)
{
  using S = c_canvas_drizzle_options;
  ctlbind(ctls, "Canvas size",  ctx(&S::canvasSize), "");
  ctlbind(ctls, "Method",  ctx(&S::method), "");
  ctlbind(ctls, "Scale",  ctx(&S::scale), "");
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

  enum CFA_COLOR_ID {
    CFA_B = 0,
    CFA_G = 1,
    CFA_R = 2,
  };

  static const int FRAME_MARGIN = 32;

  c_canvas_drizzle() = default;

  explicit c_canvas_drizzle(const c_canvas_drizzle_options & opts) :
      _opts(opts)
  {
  }

  void set_options(const c_canvas_drizzle_options & opts)
  {
    std::scoped_lock lock(_mtx);
    if ( _opts.method != opts.method || _opts.scale != opts.scale ) {
      _accumulator.release();
      _cntr.release();
      _accumulated_frames = 0;
      _last_bbox = cv::Rect();
    }
    _opts = opts;
  }

  const c_canvas_drizzle_options & options() const
  {
    return _opts;
  }

  void set_colorid(COLORID v)
  {
    if ( _colorid != v ) {
      clear();
      _colorid = v;
    }
  }

  COLORID colorid() const
  {
    return _colorid;
  }

  void set_method(CANVAS_DRIZZLE_METHOD v)
  {
    if ( _opts.method != v ) {
      clear();
      _opts.method = v;
    }
  }

  CANVAS_DRIZZLE_METHOD method() const
  {
    return _opts.method;
  }

  void set_scale(DRIZZLE_SCALE v)
  {
    if ( _opts.scale != v ) {
      clear();
      _opts.scale = v;
    }
  }

  DRIZZLE_SCALE scale() const
  {
    return _opts.scale;
  }

//  void setCanvasSize(const cv::Size & v)
//  {
//    clear();
//    _canvasSize = v;
//  }
//
//  const cv::Size & canvasSize() const
//  {
//    return _canvasSize;
//  }

  int accumulated_frames() const
  {
    return _accumulated_frames;
  }

  cv::Size accumulator_size() const
  {
    return _accumulator.size();
  }

  const cv::Mat & accumulator() const
  {
    return _accumulator;
  }

  const cv::Mat & counter() const
  {
    return _cntr;
  }

  const cv::Mat & get_accumulator() const
  {
    return _accumulator;
  }

  const cv::Mat & get_counter() const
  {
    return _cntr;
  }

//  const cv::Rect & last_bbox() const
//  {
//    return _last_bbox;
//  }

  bool add(cv::InputArray src, cv::InputArray weights, cv::InputArray rmap,
      const cv::Point & tl = cv::Point(0, 0));

  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(),
      double dscale = 1.0, int ddepth = -1, const cv::Rect & rbbox = cv::Rect()) const;

  bool get_reference_crop(cv::OutputArray ref_img, cv::OutputArray ref_mask,
      cv::Rect & bbox, double dscale = 1.0, int ddepth = -1) const;

  void reset();
  void clear();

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
  bool validateInput(cv::InputArray _src, cv::InputArray _weights, cv::InputArray _rmap,
      int & out_required_acc_channels, int & out_required_cntr_channels) const;

  cv::Size computeUnscaledCanvasSize(const cv::Size & inputFrameSize) const;

  void maintainCanvasBoundaries(cv::Rect & bbox, int margin);

  cv::Point scalePoint(const cv::Point & p) const;
  cv::Size scaleSize(const cv::Size & size) const;
  cv::Rect scaleRect(const cv::Rect & rc) const;
  cv::Rect unscaleRect(const cv::Rect & rc) const;

  static double getAccScale(DRIZZLE_SCALE scale);

  static bool generate_cfa_lut(COLORID colorid, int lut[2][2]);

protected:
  c_canvas_drizzle_options _opts;
  mutable std::mutex _mtx;
  int _cfa_lut[2][2] = {{0}};
  cv::Mat _accumulator;
  cv::Mat _cntr;
  cv::Mat _scaled_rmap;
  cv::Rect _last_bbox;
  //cv::Size _canvasSize;
  int _accumulated_frames = 0;
  COLORID _colorid = COLORID_UNKNOWN;
};
/////////////////////////////////////////////////////////////////////

#endif /* __c_frame_stacking_h__ */
