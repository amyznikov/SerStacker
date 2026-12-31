/*
 * c_noisemap_routine.cc
 *
 *  Created on: Jul 30, 2021
 *      Author: amyznikov
 */

#include "c_noisemap_routine.h"

void c_noisemap_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
  ctlbind(ctls, "print_debug", ctx(&this_class::_print_debug), ")");
}

bool c_noisemap_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
{
  if ( !_print_debug ) {
    create_noise_map(image, image, mask);
  }
  else {
    const cv::Scalar E = estimate_noise(image, image, mask);
    CF_DEBUG("Noise: {%g %g %g %g}", E[0], E[1], E[2], E[3]);
  }
  return true;
}

