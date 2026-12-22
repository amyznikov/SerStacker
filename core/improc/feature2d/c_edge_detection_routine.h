/*
 * c_edge_detection_routine.h
 *
 *  Created on: Dec 22, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_edge_detection_routine_h__
#define __c_edge_detection_routine_h__

#include <core/improc/c_image_processor.h>

class c_edge_detection_routine :
    public c_image_processor_routine
{
public:
  DECLATE_IMAGE_PROCESSOR_CLASS_FACTORY(c_edge_detection_routine,
      "edge_detection", "Canny edge detection");

  bool serialize(c_config_setting settings, bool save) final;
  bool process(cv::InputOutputArray image, cv::InputOutputArray mask = cv::noArray()) final;
  static void getcontrols(c_control_list & ctls, const ctlbind_context & ctx);

protected:
  double _threshold1 = 50.0;
  double _threshold2 = 150.0;
  int _apertureSize = 3;
  bool _L2gradient = true;
  double _blurSigma = 0.0;
};

#endif /* __c_edge_detection_routine_h__ */
