/*
 * bilinear_splatting.h
 *
 *  Created on: Dec 9, 2026
 *      Author: amyznikov
 *
 * In something crazy single call implementation of the
 *    updscaleRemap() + remap(INTER_LINEAR) + whited_average_update()
 */

#pragma once
#ifndef __bilinear_splatting_h__
#define __bilinear_splatting_h__

#include <opencv2/opencv.hpp>


bool bilinear_splatting_accumulate(cv::InputArray src, cv::InputArray weights,
    cv::InputOutputArray acc, cv::InputOutputArray cntr,
    cv::InputArray rmap,
    double accScale = 1.0, // ratio of acc pixel size / src pixel size
    const cv::Point & accTopleft = cv::Point(0, 0),
    const cv::Mat2f cuv[/*src.channels()*/] = nullptr);

bool bilinear_splatting_compute(cv::InputArray acc, cv::InputArray cntr,
    cv::OutputArray avg, cv::OutputArray mask,
    double dscale = 1.0,
    int ddepth = -1,
    const cv::Rect & crop = cv::Rect());




#endif /* __bilinear_splatting_h__ */
