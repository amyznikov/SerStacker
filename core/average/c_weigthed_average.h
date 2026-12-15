/*
 * c_weigthed_average.h
 *
 *  Created on: Dec 15, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_weigthed_average_h__
#define __c_weigthed_average_h__

#include <opencv2/opencv.hpp>

class c_weigthed_average
{
public:
  typedef c_weigthed_average this_class;
  typedef std::shared_ptr<this_class> ptr;

  bool add(cv::InputArray src, cv::InputArray weights = cv::noArray());
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const;
  void clear();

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
  cv::Mat _acc;
  cv::Mat _cntr;
  int _accumulated_frames = 0;
};



#endif /* __c_weigthed_average_h__ */
