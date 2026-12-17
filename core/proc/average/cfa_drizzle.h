/*
 * cfa_drizzle.h
 *
 *  Created on: Nov 30, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __cfa_drizzle_h__
#define __cfa_drizzle_h__

#include <opencv2/opencv.hpp>

/**
 * cfa_lut[2][2] specify Bayer pattern for BGR colors:
 * For RGGB it must be:
 *  const int _cfa_lut[2][2] = {
 *    {R, G },
 *    {G, B }
 *  };
 *  Or:
 *  const int _cfa_lut[2][2] = {
 *    {2, 1 },
 *    {1, 0 }
 *  };
 *
 */

bool cfa_drizzle_accumulate(cv::InputArray cfa_image, cv::InputArray weights,
    cv::InputOutputArray _acc, cv::InputOutputArray _cntr, cv::InputArray rmap,
    const int cfa_lut[2][2],
    double dropSize = 1.0,
    double accScale = 1.0, // ratio of acc pixel size / src pixel size
    const cv::Point & accTopleft = cv::Point(0, 0));

bool cfa_drizzle_accumulate(cv::InputArray cfa_image, cv::InputArray weights,
    cv::InputOutputArray _acc, cv::InputOutputArray _cntr, cv::InputArray rmap,
    const int cfa_lut[2][2],
    double dropSize,
    double accScale,
    const cv::Point & accTopleft,
    const cv::Mat2f uv[3]);

bool cfa_drizzle_compute(cv::InputArray acc, cv::InputArray cntr,
    cv::OutputArray avg, cv::OutputArray mask,
    double dscale = 1.0, int ddepth = -1,
    const cv::Rect & crop = cv::Rect());

#endif /* __cfa_drizzle_h__ */
