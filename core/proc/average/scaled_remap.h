/*
 * scaled_remap.h
 */
#pragma once
#ifndef __scaled_remap_h__
#define __scaled_remap_h__

#include <opencv2/opencv.hpp>

enum DRIZZLE_SCALE
{
  DRIZZLE_SCALE_10x = 1,
  DRIZZLE_SCALE_15x = 2,
  DRIZZLE_SCALE_20x = 3,
  DRIZZLE_SCALE_30x = 4,
  DRIZZLE_SCALE_40x = 5,
};

inline double get_acc_scale(DRIZZLE_SCALE scale)
{
  switch (scale) {
    case DRIZZLE_SCALE_10x: return 1.0;
    case DRIZZLE_SCALE_15x: return 1.5;
    case DRIZZLE_SCALE_20x: return 2.0;
    case DRIZZLE_SCALE_30x: return 3.0;
    case DRIZZLE_SCALE_40x: return 4.0;
    default: break;
  }
  return 0.0;
}

inline int get_grid_step(DRIZZLE_SCALE scale)
{
  switch (scale) {
    case DRIZZLE_SCALE_15x: return 3;
    case DRIZZLE_SCALE_20x: return 2;
    case DRIZZLE_SCALE_30x: return 3;
    case DRIZZLE_SCALE_40x: return 4;
    default: break;
  }
  return 1;
}

inline int scale_margin(int v, DRIZZLE_SCALE scale)
{
  switch (scale) {
    case DRIZZLE_SCALE_10x: return v;
    case DRIZZLE_SCALE_15x: return v * 3 / 2;
    case DRIZZLE_SCALE_20x: return v * 2;
    case DRIZZLE_SCALE_30x: return v * 3;
    case DRIZZLE_SCALE_40x: return v * 4;
  }
  return v;
}

inline cv::Point scale_point(const cv::Point & p, DRIZZLE_SCALE scale)
{
  switch (scale) {
    case DRIZZLE_SCALE_10x: return p;
    case DRIZZLE_SCALE_15x: return cv::Point(p.x * 3 / 2, p.y * 3 / 2);
    case DRIZZLE_SCALE_20x: return cv::Point(p.x * 2, p.y * 2);
    case DRIZZLE_SCALE_30x: return cv::Point(p.x * 3, p.y * 3);
    case DRIZZLE_SCALE_40x: return cv::Point(p.x * 4, p.y * 4);
  }
  return cv::Point();
}

inline cv::Size scale_size(const cv::Size & size, DRIZZLE_SCALE scale)
{
  switch (scale) {
    case DRIZZLE_SCALE_10x: return size;
    case DRIZZLE_SCALE_15x: return cv::Size(size.width * 3 / 2, size.height * 3 / 2);
    case DRIZZLE_SCALE_20x: return cv::Size(size.width * 2, size.height * 2);
    case DRIZZLE_SCALE_30x: return cv::Size(size.width * 3, size.height * 3);
    case DRIZZLE_SCALE_40x: return cv::Size(size.width * 4, size.height * 4);
  }
  return cv::Size();
}

inline cv::Rect scale_rect(const cv::Rect & rc, DRIZZLE_SCALE scale)
{
  switch (scale) {
    case DRIZZLE_SCALE_10x: return rc;
    case DRIZZLE_SCALE_15x: return cv::Rect(rc.x * 3 / 2, rc.y * 3 / 2, rc.width * 3 / 2, rc.height * 3 / 2);
    case DRIZZLE_SCALE_20x: return cv::Rect(rc.x * 2, rc.y * 2, rc.width * 2, rc.height * 2);
    case DRIZZLE_SCALE_30x: return cv::Rect(rc.x * 3, rc.y * 3, rc.width * 3, rc.height * 3);
    case DRIZZLE_SCALE_40x: return cv::Rect(rc.x * 4, rc.y * 4, rc.width * 4, rc.height * 4);
  }
  return cv::Rect();
}

inline cv::Rect unscale_rect(const cv::Rect & rc, DRIZZLE_SCALE scale)
{
  switch (scale) {
    case DRIZZLE_SCALE_10x:
      return rc;
    case DRIZZLE_SCALE_15x:
      return cv::Rect((rc.x * 2 + 1) / 3, (rc.y * 2 + 1) / 3, (rc.width * 2 + 1) / 3, (rc.height * 2 + 1) / 3);
    case DRIZZLE_SCALE_20x:
      return cv::Rect((rc.x + 1) / 2, (rc.y + 1) / 2, (rc.width + 1) / 2, (rc.height + 1) / 2);
    case DRIZZLE_SCALE_30x:
      return cv::Rect((rc.x + 2) / 3, (rc.y + 2) / 3, (rc.width + 2) / 3, (rc.height + 2) / 3);
    case DRIZZLE_SCALE_40x:
      return cv::Rect((rc.x + 3) / 4, (rc.y + 3) / 4, (rc.width + 3) / 4, (rc.height + 3) / 4);
  }
  return cv::Rect();
}

inline cv::Size unscale_size(const cv::Size & size, DRIZZLE_SCALE scale)
{
  switch (scale) {
    case DRIZZLE_SCALE_10x:
      return size;
    case DRIZZLE_SCALE_15x:
      return cv::Size((size.width * 2 + 1) / 3, (size.height * 2 + 1) / 3);
    case DRIZZLE_SCALE_20x:
      return cv::Size((size.width + 1) / 2, (size.height + 1) / 2);
    case DRIZZLE_SCALE_30x:
      return cv::Size((size.width + 2) / 3, (size.height + 2) / 3);
    case DRIZZLE_SCALE_40x:
      return cv::Size((size.width + 3) / 4, (size.height + 3) / 4);
  }
  return cv::Size();
}

/**
* Scaling via upscaleRemap() + cv::remap()
* for an image and optional weights/validity mask.
*
* @param src              Source frame.
* @param weights          Optional weights (CV_8U or CV_32F). If empty() and !rmap.empty(),
*                         a CV_8U validity mask is generated (255 for valid pixels, 0 for invalid).
* @param rmap             CV_32FC2 displacement map, or empty().
* @param scale            Grid scaling factor.
* @param interpolation    OpenCV interpolation method (cv::INTER_LINEAR, cv::INTER_CUBIC, etc.).
* @param validROI         Region of interest (ROI) in scaled grid coordinates.
*                         If validROI.empty(), the entire gridSize area is used.
* @param remapped_src     Output warped image.
* @param remapped_weights Output warped weights or validity mask.
* @param scratch_rmap     Temporary buffer for upscaleRemap (to avoid reallocations).
**/
bool scaled_remap(cv::InputArray src,
    cv::InputArray weights,
    cv::InputArray rmap,
    DRIZZLE_SCALE scale,
    int interpolation,
    const cv::Rect & validROI,
    cv::OutputArray remapped_src,
    cv::OutputArray remapped_weights,
    cv::Mat2f & scratch_rmap);

bool scaled_remap(cv::InputArray src,
    cv::InputArray weights,
    cv::InputArray rmap,
    DRIZZLE_SCALE scale,
    int interpolation,
    const cv::Rect & validROI,
    cv::OutputArray remapped_src,
    cv::OutputArray remapped_weights,
    cv::Mat2f & scratch_rmap,
    const cv::Mat2f uv[/*src.channes()*/]);

#endif /* __scaled_remap_h__ */
