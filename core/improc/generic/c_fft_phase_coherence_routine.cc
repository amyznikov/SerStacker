/*
 * c_fft_phase_coherence_routine.cc
 *
 *  Created on: Dec 12, 2026
 *      Author: amyznikov
 */

#include "c_fft_phase_coherence_routine.h"
#include <core/io/load_image.h>
#include <core/proc/run-loop.h>
#include <core/ssprintf.h>

template<>
const c_enum_member * members_of<c_fft_phase_coherence_routine::RefChannelMode>()
{
  static const c_enum_member members[] = {
      { c_fft_phase_coherence_routine::RefChannelAuto, "Auto", "Match channel index (or channel 0)" },
      { c_fft_phase_coherence_routine::RefChannelBlue, "Blue (0)", "Use channel 0 (Blue) from reference" },
      { c_fft_phase_coherence_routine::RefChannelGreen, "Green (1)", "Use channel 1 (Green) from reference" },
      { c_fft_phase_coherence_routine::RefChannelRed, "Red (2)", "Use channel 2 (Red / Gray) from reference" },
      { c_fft_phase_coherence_routine::RefChannelLuminance, "Luminance", "Average all reference channels" },
      { c_fft_phase_coherence_routine::RefChannelAuto },
  };

  return members;
}

void c_fft_phase_coherence_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
  ctlbind_browse_for_file(ctls, "Reference Image", ctx(&this_class::_referenceImagePath),
      "Second stack or reference image for Phase Coherence");
  ctlbind(ctls, "Channel", ctx(&this_class::_refChannel),
      "Channel to compare (outputs monochrome map, or per-channel in Auto mode)");
  ctlbind(ctls, "ppsDecomposition", ctx(&this_class::_ppsDecomposition),
      "Use Periodic+Smooth decomposition");
  ctlbind(ctls, "centerDC", ctx(&this_class::_centerDC),
      "Shift zero-frequency component to center");
}

bool c_fft_phase_coherence_routine::serialize(c_config_setting settings, bool save)
{
  if ( base::serialize(settings, save) ) {
    SERIALIZE_OPTION(settings, save, *this, _referenceImagePath);
    SERIALIZE_OPTION(settings, save, *this, _refChannel);
    SERIALIZE_OPTION(settings, save, *this, _ppsDecomposition);
    SERIALIZE_OPTION(settings, save, *this, _centerDC);
    return true;
  }
  return false;
}

bool c_fft_phase_coherence_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
{
  if ( _referenceImagePath.empty() ) {
    CF_ERROR("Reference image path is empty");
    return false;
  }

  const cv::Size size = image.size();
  const int cn = image.channels();

  if ( _loadedRefPath != _referenceImagePath || _refImage.empty() ) {
    if ( !load_image(_referenceImagePath, _refImage, cv::noArray()) || _refImage.empty() ) {
      CF_ERROR("load_image('%s') fails", _referenceImagePath.c_str());
      _loadedRefPath.clear();
      return false;
    }
    _loadedRefPath = _referenceImagePath;
  }

  if ( _refImage.size() != size ) {
    CF_ERROR("Reference image size %dx%d does not match input image size %dx%d",
        _refImage.cols, _refImage.rows, size.width, size.height);
    return false;
  }

  if ( _ppsDecomposition && VLAP.size() != size ) {
    fftGenerateDiscreteLaplacianFilter(VLAP, size, false);
  }

  auto compute_ccs = [this](const cv::Mat1f & src, cv::Mat1f & spec) {
    if ( !_ppsDecomposition ) {
      cv::dft(src, spec, cv::DFT_REAL_OUTPUT);
    }
    else {
      fftPPSDecompositionCCS(src, VLAP, spec, cv::noArray());
    }
  };

  auto extract_selected_channel = [](const cv::Mat & img, RefChannelMode mode) -> cv::Mat1f {
    const int c_num = img.channels();
    std::vector<cv::Mat1f> ch(c_num);
    if ( c_num == 1 ) {
      img.convertTo(ch[0], CV_32F);
      return ch[0];
    }

    std::vector<cv::Mat> tmp(c_num);
    cv::split(img, tmp);
    for ( int c = 0; c < c_num; ++c ) {
      tmp[c].convertTo(ch[c], CV_32F);
    }

    switch ( mode ) {
      case RefChannelRed:
        return ch[0];
      case RefChannelGreen:
        return ch[std::min(1, c_num - 1)];
      case RefChannelBlue:
        return ch[std::min(2, c_num - 1)];
      case RefChannelLuminance: {
        cv::Mat1f luma = ch[0].clone();
        for ( int c = 1; c < c_num; ++c ) {
          cv::add(luma, ch[c], luma);
        }
        luma *= (1.0f / float(c_num));
        return luma;
      }
      default:
        return ch[0];
    }
  };

  if ( _refChannel != RefChannelAuto ) {
    cv::Mat1f src_ch = extract_selected_channel(image.getMat(), _refChannel);
    cv::Mat1f ref_ch = extract_selected_channel(_refImage, _refChannel);

    cv::Mat1f src_spec, ref_spec, coh;
    compute_ccs(src_ch, src_spec);
    compute_ccs(ref_ch, ref_spec);

    fftPhaseCoherence2DCCS(src_spec, ref_spec, coh, _centerDC);
    coh.copyTo(image);
  }
  else {
    std::vector<cv::Mat1f> src_channels(cn);
    if ( cn == 1 ) {
      image.getMat().convertTo(src_channels[0], CV_32F);
    }
    else {
      std::vector<cv::Mat> tmp(cn);
      cv::split(image.getMat(), tmp);
      for ( int c = 0; c < cn; ++c ) {
        tmp[c].convertTo(src_channels[c], CV_32F);
      }
    }

    const int ref_cn = _refImage.channels();
    std::vector<cv::Mat1f> ref_channels(ref_cn);
    if ( ref_cn == 1 ) {
      _refImage.convertTo(ref_channels[0], CV_32F);
    }
    else {
      std::vector<cv::Mat> tmp(ref_cn);
      cv::split(_refImage, tmp);
      for ( int c = 0; c < ref_cn; ++c ) {
        tmp[c].convertTo(ref_channels[c], CV_32F);
      }
    }

    std::vector<cv::Mat1f> out_channels(cn);
    for ( int c = 0; c < cn; ++c ) {
      cv::Mat1f src_spec, ref_spec;
      compute_ccs(src_channels[c], src_spec);
      compute_ccs(ref_channels[std::min(c, ref_cn - 1)], ref_spec);
      fftPhaseCoherence2DCCS(src_spec, ref_spec, out_channels[c], _centerDC);
    }

    if ( cn == 1 ) {
      out_channels[0].copyTo(image);
    }
    else {
      cv::merge(out_channels, image);
    }
  }

  mask.release();
  return true;
}
