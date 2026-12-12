/*
 * c_fft_phase_coherence_routine.h
 *
 *  Created on: Dec 12, 2026
 *      Author: amyznikov
 */

#pragma once
#ifndef __c_fft_phase_coherence_routine_h__
#define __c_fft_phase_coherence_routine_h__

#include <core/improc/c_image_processor.h>
#include <core/proc/fft.h>

class c_fft_phase_coherence_routine :
    public c_image_processor_routine
{
public:
  DECLATE_IMAGE_PROCESSOR_CLASS_FACTORY(c_fft_phase_coherence_routine,
      "fft_phase_coherence", "Compute 2D FFT Phase Coherence map C(w) against reference image");

  enum RefChannelMode {
    RefChannelAuto,
    RefChannelRed,
    RefChannelGreen,
    RefChannelBlue,
    RefChannelLuminance,
  };

  bool serialize(c_config_setting settings, bool save) final;
  bool process(cv::InputOutputArray image, cv::InputOutputArray mask = cv::noArray()) final;
  static void getcontrols(c_control_list & ctls, const ctlbind_context & ctx);

protected:
  void state_changed() final
  {
    if ( !_enabled ) {
      VLAP.release();
      _refImage.release();
      _loadedRefPath.clear();
    }
  }

protected:
  std::string _referenceImagePath;
  RefChannelMode _refChannel = RefChannelAuto;
  bool _ppsDecomposition = true;
  bool _centerDC = true;

  cv::Mat1f VLAP;
  cv::Mat _refImage;
  std::string _loadedRefPath;
};

#endif /* __c_fft_phase_coherence_routine_h__ */
