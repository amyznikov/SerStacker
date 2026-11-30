/*
 * rgb_drizzle.h
 *
 *  Created on: Nov 30, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __rgb_drizzle_h__
#define __rgb_drizzle_h__

#include <opencv2/opencv.hpp>

bool rgb_drizzle_accumulate(cv::InputArray src, cv::InputArray weights,
    cv::InputOutputArray acc, cv::InputOutputArray cntr,
    const cv::Mat2f & rmap);

bool rgb_drizzle_compute(cv::InputArray acc, cv::InputArray cntr,
    cv::OutputArray avg, cv::OutputArray mask,
    double dscale = 1.0, int ddepth = -1);

#endif /* __rgb_drizzle_h__ */
