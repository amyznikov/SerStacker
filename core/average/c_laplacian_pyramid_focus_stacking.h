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

class c_laplacian_pyramid_focus_stacking
{
public:
  typedef c_laplacian_pyramid_focus_stacking this_class;
  typedef std::shared_ptr<this_class> ptr;

  enum fusing_policy {
    select_max_energy,
    weighted_average
  };

  struct options {
    enum fusing_policy fusing_policy = select_max_energy;
    bool inpaint_mask_holes = true;
    bool avgchannels = true;
    int kradius = 0;
    double ksigma = 0;
  };

  c_laplacian_pyramid_focus_stacking(const options & opts);

  bool add(cv::InputArray src, cv::InputArray mask = cv::noArray());
  bool compute(cv::OutputArray avg, cv::OutputArray mask = cv::noArray(), double dscale = 1.0, int ddepth = -1) const;
  void clear();

  int accumulated_frames() const
  {
    return _accumulated_frames;
  }

protected:
  options _opts;
  std::vector<cv::Mat> _accp;
  std::vector<cv::Mat> _cntrp;
  cv::Mat1f G;
  int _accumulated_frames = 0;
};



#endif /* __c_laplacian_pyramid_focus_stacking_h__ */
