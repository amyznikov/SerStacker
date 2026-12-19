/*
 * c_laplacian_pyramid_focus_stacking.cc
 *
 *  Created on: Nov 28, 2026
 *      Author: amyznikov
 */
#include "c_laplacian_pyramid_focus_stacking.h"
#include "weighted_average.h"
#include <core/proc/pixtype.h>
#include <core/proc/run-loop.h>
#include <core/proc/multiply.h>
#include <core/proc/divide.h>
#include <core/proc/reduce_channels.h>
#include <core/proc/inpaint/linear_interpolation_inpaint.h>
#include <core/proc/inpaint/average_pyramid_inpaint.h>
#include <core/proc/laplacian_pyramid.h>
#include <core/ssprintf.h>
#include <core/debug.h>

#ifndef ALWAYS_INLINE
#if defined(_MSC_VER)
#  define ALWAYS_INLINE __forceinline
#elif defined(__GNUC__) || defined(__clang__)
#  define ALWAYS_INLINE inline __attribute__((always_inline))
#else
#  define ALWAYS_INLINE inline
#endif
#endif // ALWAYS_INLINE

template<>
const c_enum_member* members_of<LAPLACIAN_PYRAMID_FOCUS_STACKING_FUSING_POLICY>()
{
  static const c_enum_member members[] = {
      { LAPLACIAN_PYRAMID_FOCUS_STACKING_SELECT_MAX_ENERGY, "select_max_energy", "select max laplacian energy" },
      { LAPLACIAN_PYRAMID_FOCUS_STACKING_WEIGHTED_AVERAGE, "weighted_average", "average with weighting by laplacian energy" },
      { LAPLACIAN_PYRAMID_FOCUS_STACKING_SELECT_MAX_ENERGY },
  };
  return members;
}

static double graystdev(const cv::Mat & image)
{
  cv::Scalar m, s;
  cv::meanStdDev(image, m, s);
  double sv = s[0];
  for( int i = 1, cn = image.channels(); i < cn; ++i ) {
    sv += s[i];
  }
  return sv;
}

static void update_lap(cv::Mat & lap, cv::Mat & w, const cv::Mat & G, bool avgc)
{
  if( !avgc || lap.channels() == 1 ) {
    cv::multiply(lap, lap, w);
  }
  else {
    reduce_color_channels(lap, w, cv::REDUCE_SUM);
    cv::multiply(w, w, w);
  }

  if( !G.empty() ) {
    cv::sepFilter2D(w, w, -1, G, G, cv::Point(-1, -1), 1e-12);
  }

  multiplyImages(lap, w, lap);
}


c_laplacian_pyramid_focus_stacking::c_laplacian_pyramid_focus_stacking(const c_laplacian_pyramid_focus_stacking_options & opts) :
    _opts(opts)
{
}

void c_laplacian_pyramid_focus_stacking::clear()
{
  _accp.clear();
  _cntrp.clear();
  G.release();
  _accumulated_frames = 0;
}

bool c_laplacian_pyramid_focus_stacking::add(cv::InputArray src, cv::InputArray mask,
    cv::InputArray rmap, const cv::Point & tl, const cv::Mat2f cuv[])
{
  if ( rmap.empty() ) {
    return add(src, mask, cuv);
  }

  if ( !scaled_remap(src, mask, rmap, _opts.drizzleScale, cv::INTER_LINEAR, cv::Rect(),
      _remapped_src, _remapped_mask, cuv) ) {
    CF_ERROR("scaled_remap() fails");
    return false;
  }

  return update_pyramid(_remapped_src, _remapped_mask);
}

bool c_laplacian_pyramid_focus_stacking::add(cv::InputArray src, cv::InputArray mask, const cv::Mat2f cuv[])
{
  if ( !cuv ) {
    return update_pyramid(src, mask);
  }

  if ( !scaled_remap(src, mask, cv::noArray(), _opts.drizzleScale, cv::INTER_LINEAR, cv::Rect(),
      _remapped_src, _remapped_mask, cuv) ) {
    CF_ERROR("scaled_remap() fails");
    return false;
  }

  return update_pyramid(src, mask);
}

bool c_laplacian_pyramid_focus_stacking::update_pyramid(cv::InputArray src, cv::InputArray _mask)
{
  const cv::Size srcSize = src.size();
  const int cn = src.channels();

  if( !_accp.empty() ) {
    if ( _accp.front().size() != srcSize ) {
      CF_ERROR("Bad src image size %dx%d. Initialized accumulater size is %dx%d",
          srcSize.width, srcSize.height, _accp.front().cols, _accp.front().rows);
      return false;
    }

    if( cn != _accp.front().channels() ) {
      CF_ERROR("Number of channels in input image %d not match to accumulator channels %d",
          cn, _accp.front().channels());
      return false;
    }
  }

  cv::Mat image, mask;

  if( !_mask.empty() ) {
    if( _mask.size() != srcSize ) {
      CF_ERROR("Bad mask size %dx%d not match to src image size %dx%d",
          _mask.cols(), _mask.rows(), srcSize.width, srcSize.height);
      return false;
    }
    if ( _mask.channels() == 1 ) {
      if( _mask.depth() == CV_8U ) {
        mask = _mask.getMat();
      }
      else {
        cv::compare(_mask, 0, mask, cv::CMP_GT);
      }
    }
    else {
      reduce_color_channels(_mask, mask, cv::REDUCE_MIN);
      if( _mask.depth() != CV_8U ) {
        cv::compare(mask, 0, mask, cv::CMP_GT);
      }
    }
  }

  if ( !_opts.inpaint_mask_holes ) {
    image = src.getMat();
  }
  else {
    average_pyramid_inpaint(src, mask, image, cv::noArray(), 32);
  }

  if( G.empty() && _opts.ksigma > 0  ) {
    const int kradius = (int )(std::max(1., 3 * _opts.ksigma + 0.5));
    G = cv::getGaussianKernel(std::max(0, 2 * kradius + 1),
        std::max(0., _opts.ksigma),
        CV_32F);
  }

  // Very first frame, initialize pyramid
  if( _accp.empty() ) {

    build_laplacian_pyramid(image, mask, _accp, 8, cv::BORDER_DEFAULT, nullptr);

    if( _opts.fusingPolicy == LAPLACIAN_PYRAMID_FOCUS_STACKING_WEIGHTED_AVERAGE ) {
      _cntrp.resize(_accp.size() - 1);
      for( int i = 0, n = _accp.size(); i < n - 1; ++i ) {
        update_lap(_accp[i], _cntrp[i], G, _opts.avgchannels);
      }
    }

    ++_accumulated_frames;
    return true;
  }



  // Update pyramid with every next frame

  std::vector<cv::Mat> laps;
  cv::Mat w[2], ww;

  build_laplacian_pyramid(image, mask, laps, 8, cv::BORDER_DEFAULT, nullptr);

  const int pyrsize = laps.size();
  if( pyrsize != _accp.size() ) {
    CF_ERROR("UNEXPECTED APP BUG: current pyramid size %zu not match to acc pyramid size %zu",
        laps.size(), _accp.size());
    return false;
  }

  const double sv[2] = {
      graystdev(_accp.back()),
      graystdev(laps.back())
  };

  // Always weighted average coarse level according to stdev
  cv::addWeighted(_accp.back(), sv[0] / (sv[0] + sv[1]),
      laps.back(), sv[1] / (sv[0] + sv[1]),
      0,
      _accp.back());

  // Update rest of levels according to update policy
  for( int i = 0; i < pyrsize - 1; ++i ) {

    switch (_opts.fusingPolicy) {
      case LAPLACIAN_PYRAMID_FOCUS_STACKING_SELECT_MAX_ENERGY: {

        cv::absdiff(_accp[i], 0, w[0]);
        cv::absdiff(laps[i], 0, w[1]);

        if( !G.empty() ) {
          cv::sepFilter2D(w[0], w[0], -1, G, G, cv::Point(-1, -1));
          cv::sepFilter2D(w[1], w[1], -1, G, G, cv::Point(-1, -1));
        }

        cv::compare(w[1], w[0], ww, cv::CMP_GT);
        laps[i].copyTo(_accp[i], ww);

        break;
      }

      case LAPLACIAN_PYRAMID_FOCUS_STACKING_WEIGHTED_AVERAGE:
      default: {
        update_lap(laps[i], ww, G, _opts.avgchannels);
        cv::add(laps[i], _accp[i], _accp[i]);
        cv::add(ww, _cntrp[i], _cntrp[i]);
        break;
      }
    }
  }

  ++_accumulated_frames;

  return true;
}

bool c_laplacian_pyramid_focus_stacking::compute(cv::OutputArray avg, cv::OutputArray mask,
    double dscale, int ddepth) const
{
  switch (_opts.fusingPolicy) {
    case LAPLACIAN_PYRAMID_FOCUS_STACKING_SELECT_MAX_ENERGY:
      reconstruct_laplacian_pyramid(avg, _accp);
      break;

    case LAPLACIAN_PYRAMID_FOCUS_STACKING_WEIGHTED_AVERAGE:
      default:
      if( !_accp.empty() ) {
        std::vector<cv::Mat> lpyr(_accp.size());
        for( int i = 0, n = _accp.size(); i < n - 1; ++i ) {
          divideImages(_accp[i], _cntrp[i], lpyr[i]);
        }
        lpyr.back() = _accp.back();
        reconstruct_laplacian_pyramid(avg, lpyr);
      }
      break;
  }

  return true;
}


bool serialize_laplacian_pyramid_focus_stacking_options(c_config_setting section, bool save,
    c_laplacian_pyramid_focus_stacking_options & opts)
{
  SERIALIZE_OPTION(section, save, opts, drizzleScale);
  SERIALIZE_OPTION(section, save, opts, fusingPolicy);
  SERIALIZE_OPTION(section, save, opts, ksigma);
  // SERIALIZE_OPTION(section, save, opts, kradius);
  SERIALIZE_OPTION(section, save, opts, inpaint_mask_holes);
  SERIALIZE_OPTION(section, save, opts, avgchannels);
  return true;
}
