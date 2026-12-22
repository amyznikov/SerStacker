/*
 * c_frame_registration.cc
 *
 *  Created on: Sep 28, 2020
 *      Author: amyznikov
 */

#include "c_frame_registration.h"
#include <core/proc/feature2d/feature2d_settings.h>
#include <core/proc/image_correlation.h>
#include <core/proc/pixtype.h>
#include <core/proc/morphse.h>
#include <core/proc/histogram-tools.h>
#include <core/get_time.h>
#include <core/debug.h>

bool load_settings(c_config_setting settings, c_ecc_registration_options * opts)
{
  LOAD_OPTION(settings, *opts, image_scale);
  LOAD_OPTION(settings, *opts, min_rho);
//  LOAD_OPTION(settings, *opts, normalization_scale);
//  LOAD_OPTION(settings, *opts, normalization_eps);
//  LOAD_OPTION(settings, *opts, ecch_estimate_translation_first);

  if ( auto group = SERIALIZE_GROUP(settings, false, "ecch")) {
    load_settings(group, &opts->ecch);
  }

  return true;
}

bool save_settings(c_config_setting settings, const c_ecc_registration_options & opts)
{
  SAVE_OPTION(settings, opts, image_scale);
  SAVE_OPTION(settings, opts, min_rho);
//  SAVE_OPTION(settings, opts, normalization_scale);
//  SAVE_OPTION(settings, opts, normalization_eps);
//  SAVE_OPTION(settings, opts, ecch_estimate_translation_first);

  if ( auto group = SERIALIZE_GROUP(settings, true, "ecch")) {
    save_settings(group, opts.ecch);
  }

  return true;
}

bool load_settings(c_config_setting settings, c_eccflow_registration_options * opts)
{
  LOAD_OPTION(settings, *opts, update_multiplier);
  LOAD_OPTION(settings, *opts, input_smooth_sigma);
  LOAD_OPTION(settings, *opts, reference_smooth_sigma);
  LOAD_OPTION(settings, *opts, max_iterations);
  LOAD_OPTION(settings, *opts, support_scale);
  LOAD_OPTION(settings, *opts, min_image_size);
  LOAD_OPTION(settings, *opts, max_pyramid_level);
  LOAD_OPTION(settings, *opts, noise_level);
  LOAD_OPTION(settings, *opts, scale_factor);
  LOAD_OPTION(settings, *opts, downscale_method);
  return true;
}

bool save_settings(c_config_setting settings, const c_eccflow_registration_options & opts)
{
  SAVE_OPTION(settings, opts, update_multiplier);
  SAVE_OPTION(settings, opts, input_smooth_sigma);
  SAVE_OPTION(settings, opts, reference_smooth_sigma);
  SAVE_OPTION(settings, opts, max_iterations);
  SAVE_OPTION(settings, opts, support_scale);
  SAVE_OPTION(settings, opts, min_image_size);
  SAVE_OPTION(settings, opts, max_pyramid_level);
  SAVE_OPTION(settings, opts, noise_level);
  SAVE_OPTION(settings, opts, scale_factor);
  SAVE_OPTION(settings, opts, downscale_method);
  return true;
}


bool load_settings(c_config_setting settings, c_feature_registration_options * opts)
{
  c_config_setting section;

  LOAD_OPTION(settings, *opts, scale);
  LOAD_OPTION(settings, *opts, sp_eps);
//  LOAD_OPTION(settings, *opts, registration_channel);

  if ( (section = settings["sparse_feature_detector"]).isGroup() ) {
    load_settings(section, &opts->sparse_feature_extractor_and_matcher.detector);
  }
  if ( (section = settings["sparse_feature_descriptor"]).isGroup() ) {
    load_settings(section, &opts->sparse_feature_extractor_and_matcher.descriptor);
  }
  if ( (section = settings["sparse_feature_matcher"]).isGroup() ) {
    load_settings(section, &opts->sparse_feature_extractor_and_matcher.matcher);
  }
  if ( (section = settings["estimate_options"]).isGroup() ) {
    load_settings(section, &opts->estimate_options);
  }
  return true;
}

bool save_settings(c_config_setting settings, const c_feature_registration_options & opts)
{
  c_config_setting section;

  SAVE_OPTION(settings, opts, scale);
  SAVE_OPTION(settings, opts, sp_eps);
//  SAVE_OPTION(settings, opts, registration_channel);

  if ( (section = settings.add_group("sparse_feature_detector")).isGroup() ) {
    save_settings(section, opts.sparse_feature_extractor_and_matcher.detector);
  }
  if ( (section = settings.add_group("sparse_feature_descriptor")).isGroup() ) {
    save_settings(section, opts.sparse_feature_extractor_and_matcher.descriptor);
  }
  if ( (section = settings.add_group("sparse_feature_matcher")).isGroup() ) {
    save_settings(section, opts.sparse_feature_extractor_and_matcher.matcher);
  }
  if ( (section = settings.add_group("estimate_options")).isGroup() ) {
    save_settings(section, opts.estimate_options);
  }

  return true;
}

bool load_settings(c_config_setting settings, c_image_registration_options * opts)
{
  c_config_setting section;

  LOAD_OPTION(settings, *opts, motion_type);
  //LOAD_OPTION(settings, *opts, ecc_registration_channel);
  LOAD_OPTION(settings, *opts, interpolation);
  LOAD_OPTION(settings, *opts, border_mode);
  LOAD_OPTION(settings, *opts, border_value);
  LOAD_OPTION(settings, *opts, enable_phase_correlate);
  LOAD_OPTION(settings, *opts, enable_feature_registration);
  LOAD_OPTION(settings, *opts, enable_ecc_registration);
  LOAD_OPTION(settings, *opts, enable_eccflow_registration);
  LOAD_OPTION(settings, *opts, accumulate_and_compensate_turbulent_flow);
  LOAD_OPTION(settings, *opts, phase_correlate_min_rotation_score);
  LOAD_OPTION(settings, *opts, phase_correlate_min_translation_score);

  if( (section = settings["phase_correlate"]).isGroup() ) {
    load_settings(section, &opts->phase_correlate);
  }

  if( (section = settings["feature_registration"]).isGroup() ) {
    load_settings(section, &opts->feature_registration);
  }

  if( (section = settings["ecc"]).isGroup() ) {
    load_settings(section, &opts->ecc);
  }

  if( (section = settings["eccflow"]).isGroup() ) {
    load_settings(section, &opts->eccflow);
  }


  return true;
}

bool save_settings(c_config_setting settings, const c_image_registration_options & opts)
{
  c_config_setting section;

  SAVE_OPTION(settings, opts, motion_type);
  // SAVE_OPTION(settings, opts, ecc_registration_channel);
  SAVE_OPTION(settings, opts, interpolation);
  SAVE_OPTION(settings, opts, border_mode);
  SAVE_OPTION(settings, opts, border_value);
  SAVE_OPTION(settings, opts, enable_phase_correlate);
  SAVE_OPTION(settings, opts, enable_feature_registration);
  SAVE_OPTION(settings, opts, enable_ecc_registration);
  SAVE_OPTION(settings, opts, enable_eccflow_registration);
  SAVE_OPTION(settings, opts, accumulate_and_compensate_turbulent_flow);
  SAVE_OPTION(settings, opts, phase_correlate_min_rotation_score);
  SAVE_OPTION(settings, opts, phase_correlate_min_translation_score);

  if( (section = settings.add_group("phase_correlate")).isGroup() ) {
    save_settings(section, opts.phase_correlate);
  }

  if( (section = settings.add_group("feature_registration")).isGroup() ) {
    save_settings(section, opts.feature_registration);
  }

  if( (section = settings.add_group("ecc")).isGroup() ) {
    save_settings(section, opts.ecc);
  }

  if( (section = settings.add_group("eccflow")).isGroup() ) {
    save_settings(section, opts.eccflow);
  }

  return true;
}


namespace {

void extract_matched_positions(const std::vector<cv::KeyPoint> & current_keypoints,
    const std::vector<cv::KeyPoint> & reference_keypoints,
    const std::vector<cv::DMatch > & matches,
    std::vector<cv::Point2f> * current_positions,
    std::vector<cv::Point2f> * reference_positions )
{
  current_positions->clear(), current_positions->reserve(matches.size());
  reference_positions->clear(), reference_positions->reserve(matches.size());

  for ( const auto & m : matches ) {
    current_positions->emplace_back(current_keypoints[m.queryIdx].pt);
    reference_positions->emplace_back(reference_keypoints[m.trainIdx].pt);
  }
}


static void scaleImage(double scale, cv::InputArray _src, cv::InputArray _srcm,
    cv::OutputArray dst, cv::OutputArray dstm)
{
  INSTRUMENT_REGION("");

  const cv::Mat src = _src.getMat();
  const cv::Mat srcm = _srcm.getMat();

  if( std::abs(scale - 0.5) < 1e-2 ) {
    cv::pyrDown(src, dst);
    if( !srcm.empty() ) {
      cv::pyrDown(srcm, dstm, dst.size());
      cv::compare(dstm.getMat(), cv::Scalar::all(250), dstm, cv::CMP_GE);
    }
  }
  else {
    cv::resize(src, dst, cv::Size(0, 0), scale, scale, cv::INTER_AREA);
    if( !srcm.empty() ) {
      cv::resize(srcm, dstm, dst.size(), 0, 0, cv::INTER_AREA);
      cv::compare(dstm.getMat(), cv::Scalar::all(250), dstm, cv::CMP_GE);
    }
  }
}
;

/*
 * Pyramid down to specific level
 */
bool ecc_downscale(cv::InputArray src, cv::Mat & dst, int level, int border_mode)
{
  cv::pyrDown(src, dst, cv::Size(), border_mode);
  for ( int l = 1; l < level; ++l ) {
    cv::pyrDown(dst, dst, cv::Size(), border_mode);
  }
  return true;
}

/*
 * Pyramid up to specific size
 */
bool ecc_upscale(cv::Mat & image, cv::Size dstSize)
{
  const cv::Size inputSize =
      image.size();

  if ( inputSize != dstSize ) {

    std::vector<cv::Size> spyramid;

    spyramid.emplace_back(dstSize);

    while ( 42 ) {

      const cv::Size nextSize((spyramid.back().width + 1) / 2,
          (spyramid.back().height + 1) / 2);

      if ( nextSize == inputSize ) {
        break;
      }

      if ( nextSize.width < inputSize.width || nextSize.height < inputSize.height ) {

        CF_ERROR("FATAL: invalid next size : nextSize=%dx%d inputSize=%dx%d",
            nextSize.width, nextSize.height,
            inputSize.width, inputSize.height);

        return false;
      }

      spyramid.emplace_back(nextSize);
    }

    for ( int i = spyramid.size() - 1; i >= 0; --i ) {
      cv::pyrUp(image, image, spyramid[i]);
    }
  }

  return true;
}

} // namespace

c_frame_registration::c_frame_registration()
{
}

c_frame_registration::c_frame_registration(const c_image_registration_options & options) :
    _options(options)
{
}

const c_image_registration_status & c_frame_registration::status() const
{
  return _current_status;
}

c_image_registration_options & c_frame_registration::options()
{
  return _options;
}

const c_image_registration_options & c_frame_registration::options() const
{
  return _options;
}

void c_frame_registration::set_image_transform(const c_image_transform::sptr & transform)
{
  if( (_image_transform = transform) ) {
    _image_transform_defaut_parameters =
        _image_transform->parameters();
  }

  _ecch.set_image_transform(_image_transform.get());
}

const c_image_transform::sptr & c_frame_registration::image_transform() const
{
  return _image_transform;
}

void c_frame_registration::set_current_timestamp(double v, bool valid)
{
  _current_timestamp = v;
  _has_valid_current_timestamp = valid;
}

double c_frame_registration::current_timestamp() const
{
  return _current_timestamp;
}

bool c_frame_registration::has_valid_current_timestamp() const
{
  return _has_valid_current_timestamp;
}

void c_frame_registration::set_reference_timestamp(double v, bool valid)
{
  _reference_timestamp = v;
  _has_valid_reference_timestamp = valid;
}

double c_frame_registration::reference_timestamp() const
{
  return _reference_timestamp;
}

bool c_frame_registration::has_valid_reference_timestamp() const
{
  return _has_valid_reference_timestamp;
}



bool c_frame_registration::create_image_transfrom()
{
  if( !_image_transform ) {
    if( !(_image_transform = ::create_image_transform(_options.motion_type)) ) {

      CF_ERROR("create_image_transform(type=%s (%d)) fails",
          toCString(_options.motion_type),
          _options.motion_type);

      return false;
    }

    _image_transform->parameters().copyTo(_image_transform_defaut_parameters);
  }

  return true;
}


const cv::Mat & c_frame_registration::reference_feature_image() const
{
  return _reference_feature_image;
}

const cv::Mat & c_frame_registration::reference_feature_mask() const
{
  return _reference_feature_mask;
}

const cv::Mat & c_frame_registration::reference_ecc_image() const
{
  return _ecch.reference_image();
}

const cv::Mat & c_frame_registration::reference_ecc_mask() const
{
  return _ecch.reference_mask();
}

const cv::Mat & c_frame_registration::current_feature_image() const
{
  return _current_feature_image;
}

const std::vector<cv::KeyPoint> & c_frame_registration::current_keypoints() const
{
  static const std::vector<cv::KeyPoint> _empty;
  return _sparse_feature_extractor_and_matcher ? _sparse_feature_extractor_and_matcher->current_keypoints() : _empty;
}

const cv::Mat & c_frame_registration::current_feature_mask() const
{
  return _current_feature_mask;
}

const cv::Mat & c_frame_registration::current_ecc_image() const
{
  return _ecch.current_image();
}

const cv::Mat & c_frame_registration::current_ecc_mask() const
{
  return _ecch.current_mask();
}

const cv::Mat2f& c_frame_registration::current_remap()
{
  if( !_is_valid_current_remap ) {
    if( !_image_transform ) {
      CF_ERROR("APP BUG: _image_transform is null");
    }
    else if( !_image_transform->create_remap(_reference_frame_size, _current_remap) ) {
      CF_ERROR("image_transform_->create_remap(size=%dx%d) fails",
          _reference_frame_size.width, _reference_frame_size.height);
    }
    else if( _current_remap.size() != _reference_frame_size ) {
      CF_ERROR("APP BUG: _image_transform->create_remap(size=%dx%d) returns unexpected map size %d%d",
          _reference_frame_size.width, _reference_frame_size.height,
          _current_remap.cols, _current_remap.rows);
    }
  }

  return _current_remap;
}

const c_sparse_feature_extractor_and_matcher::sptr & c_frame_registration::create_sparse_feature_extractor_and_matcher()
{
  if ( _options.enable_feature_registration && !_sparse_feature_extractor_and_matcher ) {

    _sparse_feature_extractor_and_matcher =
        c_sparse_feature_extractor_and_matcher::create(_options.feature_registration.sparse_feature_extractor_and_matcher);

    if ( !_sparse_feature_extractor_and_matcher ) {
      CF_FATAL("c_sparse_feature_extractor_and_matcher::create() fails");
    }
  }

  return _sparse_feature_extractor_and_matcher;
}

const c_sparse_feature_extractor_and_matcher::sptr & c_frame_registration::sparse_feature_extractor_and_matcher() const
{
  return _sparse_feature_extractor_and_matcher;
}

//c_sparse_feature_extractor::sptr c_frame_registration::create_keypoints_extractor() const
//{
//  return create_sparse_feature_extractor(options_.feature_registration.sparse_feature_extractor);
//}
//
//const c_sparse_feature_extractor::sptr & c_frame_registration::set_keypoints_extractor(const c_sparse_feature_extractor::sptr & extractor)
//{
//  return this->keypoints_extractor_ = extractor;
//}
//
//const c_sparse_feature_extractor::sptr & c_frame_registration::keypoints_extractor() const
//{
//  return this->keypoints_extractor_;
//}

//const c_ecc_forward_additive & c_frame_registration::ecc() const
//{
//  return this->ecc_;
//}

const c_ecch & c_frame_registration::ecch() const
{
  return this->_ecch;
}

const c_eccflow & c_frame_registration::eccflow() const
{
  return this->_eccflow;
}

//const c_jovian_derotation & c_frame_registration::jovian_derotation() const
//{
//  return this->jovian_derotation_;
//}
//
//c_jovian_derotation & c_frame_registration::jovian_derotation()
//{
//  return this->jovian_derotation_;
//}

//const c_jovian_derotation2 & c_frame_registration::jovian_derotation() const
//{
//  return this->_jovian_derotation;
//}
//
//c_jovian_derotation2 & c_frame_registration::jovian_derotation()
//{
//  return this->_jovian_derotation;
//}
//
//const c_saturn_derotation & c_frame_registration::saturn_derotation() const
//{
//  return this->_saturn_derotation;
//}
//
//c_saturn_derotation & c_frame_registration::saturn_derotation()
//{
//  return this->_saturn_derotation;
//}

void c_frame_registration::set_feature_image_preprocessor(const image_preprocessor_function & func)
{
  _feature_image_preprocessor = func;
}

const c_frame_registration::image_preprocessor_function & c_frame_registration::feature_image_preprocessor() const
{
  return _feature_image_preprocessor;
}

void c_frame_registration::set_ecc_image_preprocessor(const image_preprocessor_function & func)
{
  _ecc_image_preprocessor = func;
}

const c_frame_registration::image_preprocessor_function & c_frame_registration::ecc_image_preprocessor() const
{
  return _ecc_image_preprocessor;
}

void c_frame_registration::set_debug_path(const std::string & v)
{
  _debug_path = v;
}

const std::string& c_frame_registration::debug_path() const
{
  return _debug_path;
}

bool c_frame_registration::setup_reference_frame(cv::InputArray _reference_image, cv::InputArray _reference_mask)
{
  INSTRUMENT_REGION("c_frame_registration");

  cv::Mat reference_image, reference_mask;
  cv::Mat reference_ecc_image, reference_ecc_mask;
  cv::Mat reference_eccflow_mask;

  //_current_remap.release();
  _is_valid_current_remap = false;

  if ( _reference_image.channels() == 1 ) {
    reference_image = _reference_image.getMat();
  }
  else {
    cv::cvtColor(_reference_image, reference_image, cv::COLOR_BGR2GRAY);
  }

  if( !_reference_mask.empty() ) {
    if( _reference_mask.depth() == CV_8U ) {
      reference_mask = _reference_mask.getMat();
    }
    else {
      cv::compare(_reference_mask, 0, reference_mask, cv::CMP_GT);
    }
  }

  _reference_frame_size = reference_image.size();
  memset(&_current_status.timings, 0, sizeof(_current_status.timings));

  /////////////////////////////////////////////////////////////////////////////
  if ( _options.enable_phase_correlate || _options.enable_eccflow_registration || _options.enable_ecc_registration ) {
    reference_ecc_image = reference_image;
    reference_ecc_mask = reference_mask;
//    if( !extract_channel(reference_image, reference_ecc_image, reference_mask, reference_ecc_mask,
//        _options.ecc_registration_channel, CV_32F, true) ) {
//      CF_ERROR("extract_channel(registration_channel_=%d) fails", _options.ecc_registration_channel);
//      return false;
//    }
  }

  /////////////////////////////////////////////////////////////////////////////
  if( _options.enable_phase_correlate ) {
    if( !_phase_correlate.setup(reference_ecc_image.size(), _options.phase_correlate) ) {
      CF_ERROR("_phase_correlate.setup() fails");
      return false;
    }
    if( !_phase_correlate.setReferenceImage(reference_ecc_image, reference_ecc_mask) ) {
      CF_ERROR("_phase_correlate.setReferenceImage() fails");
      return false;
    }
  }
  else if( _options.enable_feature_registration ) {

    // Must be called before create_feature_image() as the
    // detector and descryptor types are used for feature image pre-processing

    CF_DEBUG("Call create_sparse_feature_extractor_and_matcher()");

    if( !create_sparse_feature_extractor_and_matcher() ) {
      CF_ERROR("create_sparse_feature_extractor_and_matcher() fails");
      return false;
    }

    if( !extract_reference_features(reference_image, reference_mask) ) {
      CF_ERROR("extract_reference_features() fails");
      return false;
    }
  }

  if( _options.enable_ecc_registration  || _options.enable_eccflow_registration ) {
    if ( _ecc_image_preprocessor ) {
      _ecc_image_preprocessor(reference_ecc_image, reference_ecc_mask);
    }

    if( _options.enable_ecc_registration ) {
      _ecch.set_options(_options.ecc.ecch);

      cv::Mat1f ecc_image;
      cv::Mat1b ecc_mask;

      if( _options.ecc.image_scale > 0 && _options.ecc.image_scale != 1 ) {
        scaleImage(_options.ecc.image_scale, reference_ecc_image, reference_ecc_mask, ecc_image, ecc_mask);
      }
      else {
        ecc_image = reference_ecc_image;
        ecc_mask = reference_ecc_mask;
      }

      if( !_ecch.set_reference_image(ecc_image, ecc_mask) ) {
        CF_ERROR("_ecch.set_reference_image() fails");
        return false;
      }
    }

    if( _options.enable_eccflow_registration ) {
      INSTRUMENT_REGION("enable_eccflow_registration");

      _eccflow.set_update_multiplier(_options.eccflow.update_multiplier);
      _eccflow.set_max_iterations(_options.eccflow.max_iterations);
      _eccflow.set_support_scale(_options.eccflow.support_scale);
      _eccflow.set_min_image_size(_options.eccflow.min_image_size);
      _eccflow.set_max_pyramid_level(_options.eccflow.max_pyramid_level);
      _eccflow.set_downscale_method(_options.eccflow.downscale_method);
      _eccflow.set_scale_factor(_options.eccflow.scale_factor);
      _eccflow.set_input_smooth_sigma(_options.eccflow.input_smooth_sigma);
      _eccflow.set_reference_smooth_sigma(_options.eccflow.reference_smooth_sigma);
      _eccflow.set_noise_level(_options.eccflow.noise_level);
      _eccflow.set_scale_factor(_options.eccflow.scale_factor);

      if (reference_eccflow_mask.empty() ) {
        reference_eccflow_mask = reference_ecc_mask;
      }

      if( !_eccflow.set_reference_image(reference_ecc_image, reference_eccflow_mask) ) {
        CF_ERROR("_eccflow.set_reference_image() fails");
        return false;
      }
    }
  }

  return true;
}

bool c_frame_registration::register_frame(cv::InputArray _current_image, cv::InputArray _current_mask,
    cv::OutputArray dst, cv::OutputArray dstmask)
{
  INSTRUMENT_REGION("");

  cv::Mat current_image, current_mask;
  cv::Mat ecc_image, ecc_mask;
  cv::Mat eccflow_mask;
  double rho = -1;

  double start_time = 0, total_time = 0;
  double t0, t1;

  bool have_transform = false;


  start_time = get_realtime_ms();

  if( !create_image_transfrom() ) {
    CF_ERROR("create_image_transfrom() fails");
    return false;
  }

  if ( _current_image.channels() == 1 ) {
    current_image = _current_image.getMat();
  }
  else {
    cv::cvtColor(_current_image, current_image, cv::COLOR_BGR2GRAY);
  }

  if( !_current_mask.empty() ) {
    if( _current_mask.depth() == CV_8U ) {
      current_mask = _current_mask.getMat();
    }
    else {
      cv::compare(_current_mask, 0, current_mask, cv::CMP_GT);
    }
  }

  _is_valid_current_remap = false;
  _current_frame_size = current_image.size();

  _image_transform->set_reference_points(cv::Vec2f(_reference_frame_size.width / 2, _reference_frame_size.height / 2),
      cv::Vec2f(_current_frame_size.width / 2, _current_frame_size.height / 2));

  _image_transform->set_parameters(_image_transform_defaut_parameters);

  if ( !_options.enable_ecc_registration || _options.ecc.image_scale <= 0 ) {
    _ecch.set_image_transform(nullptr);
  }
  else {
    _ecch.set_image_transform(_image_transform.get());
  }

  memset(&_current_status.timings, 0, sizeof(_current_status.timings));


  ///////////////////////////////////////////////////////////////////////////////////////////
  if ( _options.enable_phase_correlate || _options.enable_eccflow_registration || _options.enable_ecc_registration ) {
    ecc_image = current_image;
    ecc_mask = current_mask;
  }

  /////////////////////////////////////////////////////////////////////////////
  if( _options.enable_phase_correlate ) {
    if ( _options.phase_correlate.estimateRotation || _options.phase_correlate.estimateTranslation ) {

      cv::Vec2f Translation;
      double Rotation = 0;

      if ( !_phase_correlate.setCurrentImage(ecc_image, ecc_mask) ) {
        CF_ERROR("_phase_correlate.setCurrentImage() fails");
        return false;
      }

      if ( !_phase_correlate.compute(Rotation, Translation) ) {
        CF_ERROR("_phase_correlate.compute() fails");
        return false;
      }

      if( _options.phase_correlate.estimateRotation ) {
        const double score = _phase_correlate.rotationScore();
        if( score < _options.phase_correlate_min_rotation_score ) {
          CF_DEBUG("_phase_correlate: bad rotation score=%g / %g", score,
              _options.phase_correlate_min_rotation_score);
          return false;
        }
      }

      if( _options.phase_correlate.estimateTranslation ) {
        const double score = _phase_correlate.translationScore();
        if( score < _options.phase_correlate_min_translation_score ) {
          CF_DEBUG("_phase_correlate: bad translation score=%g / %g", score,
              _options.phase_correlate_min_translation_score);
          return false;
        }
      }

      if ( _options.phase_correlate.estimateTranslation ) {
        const cv::Vec2f & Cc = _image_transform->Cc();
        const cv::Vec2f & Cr = _image_transform->Cr();
        _image_transform->set_translation(Cr - Cc - Translation);
        have_transform = true;
      }

      if ( _options.phase_correlate.estimateRotation ) {
        _image_transform->set_rotation(-Rotation);
        have_transform = true;
      }
    }
  }

  if( !have_transform && _options.enable_feature_registration ) {

    t0 = get_realtime_ms();
    if( !estimate_feature_transform(current_image, current_mask, _image_transform.get()) ) {
      CF_ERROR("estimate_feature_transform() fails");
      return false;
    }
    _current_status.timings.estimate_feature_transform = (t1 = get_realtime_ms()) - t0, t0 = t1;
    have_transform = true;
  }


  /////////////////////////////////////////////////////////////////////////////
  if( _options.enable_eccflow_registration || _options.enable_ecc_registration ) {
    if ( _ecc_image_preprocessor ) {
      _ecc_image_preprocessor(ecc_image, ecc_mask);
    }
  }
  /////////////////////////////////////////////////////////////////////////////

  if( _options.enable_ecc_registration ) {

    cv::Mat1f current_ecc_image;
    cv::Mat1b current_ecc_mask;

    t0 = get_realtime_ms();

    _current_status.timings.extract_ecc_image = (t1 = get_realtime_ms()) - t0, t0 = t1;

    if( _options.ecc.image_scale > 0 && _options.ecc.image_scale != 1 ) {
      scaleImage(_options.ecc.image_scale, ecc_image, ecc_mask, current_ecc_image, current_ecc_mask);
      if( have_transform ) {
        _image_transform->scale_transfrom(_options.ecc.image_scale);
      }
    }
    else {
      current_ecc_image = ecc_image;
      current_ecc_mask = ecc_mask;
    }

    if( !_ecch.align(current_ecc_image, current_ecc_mask) ) {

      CF_ERROR("_ecch.align() fails: eps=%g/%g iterations=%d/%d",
          _ecch.eps(), _ecch.xtol(),
          _ecch.num_iterations(), _ecch.max_iterations());

      return false;
    }

#if 0
    rho = compute_image_correlation_sw(_ecch.reference_image(), _ecch.remapped_current_image(),
        ~_ecch.remapped_current_zmask());
#else
    rho = compute_image_correlation(_ecch.reference_image(), _ecch.remapped_current_image(),
        ~_ecch.remapped_current_zmask());
#endif
    if( rho < _options.ecc.min_rho ) {
      CF_ERROR("Poor aligned image correlation: rho = %g / %g", rho, _options.ecc.min_rho);
      return false;
    }

    if( _options.ecc.image_scale > 0 &&  _options.ecc.image_scale != 1 ) {
      _image_transform->scale_transfrom(1. / _options.ecc.image_scale);
    }

    _current_status.timings.ecc_align = (t1 = get_realtime_ms()) - t0, t0 = t1;

    have_transform = true;

    if ( _options.ecc.image_scale == 1 ) {
      _current_remap = _ecch.current_remap();
      _is_valid_current_remap = true;
    }
  }

  /////////////////////////////////////////////////////////////////////////////

  if ( (_options.enable_eccflow_registration || dst.needed() || dstmask.needed()) ) {
    t0 = get_realtime_ms();

    if ( !_is_valid_current_remap ) {
//      CF_DEBUG("C _image_transform->create_remap: _reference_frame_size=%dx%d ecc_image: %dx%d",
//          _reference_frame_size.width, _reference_frame_size.height,
//          ecc_image.cols, ecc_image.rows);
      if( !_image_transform->create_remap(_reference_frame_size, _current_remap) ) {
        CF_ERROR("image_transform_->create_remap(size=%dx%d) fails",
            _reference_frame_size.width, _reference_frame_size.height);
        return false;
      }
//      CF_DEBUG("R _image_transform->create_remap");
    }

    if( _current_remap.size() != _reference_frame_size ) {
      CF_ERROR("APP BUG: _image_transform->create_remap(size=%dx%d) returns unexpected map size %d%d",
          _reference_frame_size.width, _reference_frame_size.height,
          _current_remap.cols, _current_remap.rows);
      return false;
    }
    _current_status.timings.create_remap = get_realtime_ms() - t0;
    _is_valid_current_remap = true;
  }

  if( _options.enable_eccflow_registration ) {
    INSTRUMENT_REGION("eccflow_registration");

    t0 = get_realtime_ms();

    _current_status.timings.extract_eccflow_image = (t1 = get_realtime_ms()) - t0, t0 = t1;

    if ( eccflow_mask.empty() ) {
      eccflow_mask = ecc_mask;
    }

    CF_DEBUG("C _eccflow.compute");
    if( !_eccflow.compute(ecc_image, _current_remap, eccflow_mask) ) {
      CF_ERROR("_.compute() fails");
      return false;
    }
    CF_DEBUG("R _eccflow.compute");

    _current_status.timings.eccflow_align = (t1 = get_realtime_ms()) - t0, t0 = t1;
  }

  ///////////////


  if( dst.needed() || dstmask.needed() ) {

    t0 = get_realtime_ms();

    if( !remap(current_image, dst, current_mask, dstmask) ) {
      CF_ERROR("c_frame_registration::remap() fails");
      return false;
    }

    _current_status.timings.remap = (t1 = get_realtime_ms()) - t0;
  }

  total_time = get_realtime_ms() - start_time;

  CF_DEBUG("\nREGISTER: %g ms\n"
      "extract_feature_image: %g ms\n"
      "estimate_feature_transform: %g ms\n"
      "extract_ecc_image: %g ms\n"
      "ecc: rho=%g/%g eps=%g/%g iterations=%d/%d  %g ms (%g ms/it)\n"
      "create_remap: %g ms\n"
      "extract__image: %g ms\n"
      "_align: %g ms\n"
      "remap : %g ms\n"
      "",
      total_time,
      _current_status.timings.extract_feature_image,
      _current_status.timings.estimate_feature_transform,
      _current_status.timings.extract_ecc_image,

      rho, _options.ecc.min_rho,
      _ecch.eps(), _ecch.xtol(),
      _ecch.num_iterations(), _ecch.max_iterations(),
      _current_status.timings.ecc_align, _current_status.timings.ecc_align / (_ecch.num_iterations() + 1),

      _current_status.timings.create_remap,
      _current_status.timings.extract_eccflow_image,
      _current_status.timings.eccflow_align,

      _current_status.timings.remap
      );

  return true;
}

bool c_frame_registration::create_feature_image(cv::InputArray _src, cv::InputArray _srcm,
    cv::OutputArray dst, cv::OutputArray dstm) const
{
  INSTRUMENT_REGION("");

  if ( _src.channels() != 1 ) {
    CF_ERROR("APP BUG: single-channel _src image expected.");
    return false;
  }

  cv::Mat src, srcm;

  if ( !_feature_image_preprocessor ) {
    src = _src.getMat();
    srcm = _srcm.getMat();
  }
  else {
    // copy is required
    INSTRUMENT_REGION("copy");
    _src.copyTo(src), _srcm.copyTo(srcm);
    _feature_image_preprocessor(src, srcm);
  }

//  if ( src.channels() != 1 ) {
//    if( _options.feature_registration.registration_channel != color_channel_dont_change ) {
//      if( !extract_channel(src, src, srcm, srcm, _options.feature_registration.registration_channel) ) {
//        CF_ERROR("extract_channel(feature_registration.registration_channel=%d) fails",
//            _options.feature_registration.registration_channel);
//        return false;
//      }
//    }
//  }

  if( _options.feature_registration.scale > 0 && _options.feature_registration.scale != 1 ) {
    scaleImage(_options.feature_registration.scale, src, srcm, src, srcm);
  }

  const auto allowed_depths  =
      detector_supported_depths(_options.feature_registration.sparse_feature_extractor_and_matcher.detector.type);

  if( !is_depth_supported(allowed_depths, src.depth()) ) {
    double minv = 0, maxv = 1;
    const int ddepth = *allowed_depths.begin();
    getDataRangeForPixelDepth(ddepth, &minv, &maxv);
    // TODO: dark frame subtraction could produce negative pixel values, star extractor may be sensitive.
    // cv::max(src, cv::Scalar(0), src);
    autoClip(src, srcm, src, 0.01, 0.9999, minv, maxv, ddepth);
  }

  dst.move(src);
  if ( dstm.needed() ) {
    dstm.move(srcm);
  }

  return true;
}

//bool c_frame_registration::create_ecc_image(cv::InputArray src, cv::InputArray srcm,
//    cv::OutputArray dst, cv::OutputArray dstm) const
//{
//  if( !extract_channel(src, dst, srcm, dstm, _options.ecc_registration_channel, CV_32F, true) ) {
//    CF_ERROR("extract_channel(registration_channel_=%d) fails", _options.ecc_registration_channel);
//    return false;
//  }
//
//  if ( _ecc_image_preprocessor ) {
//    _ecc_image_preprocessor(dst.getMatRef(), dstm.getMatRef());
//  }
//
//  return true;
//}

bool c_frame_registration::extract_reference_features(cv::InputArray reference_image, cv::InputArray reference_mask)
{
  if( !create_feature_image(reference_image, reference_mask, _reference_feature_image, _reference_feature_mask) ) {
    CF_ERROR("create_feature_image(reference_image) fails");
    return false;
  }

  CF_DEBUG("Reference_feature_image: %dx%d channels=%d  depth=%d mask: %dx%d channels=%d depth=%d",
      _reference_feature_image.cols, _reference_feature_image.rows,
      _reference_feature_image.channels(),
      _reference_feature_image.depth(),
      _reference_feature_mask.cols, _reference_feature_mask.rows,
      _reference_feature_mask.channels(),
      _reference_feature_mask.depth());

  if( !_sparse_feature_extractor_and_matcher->setup_reference_frame(_reference_feature_image, _reference_feature_mask) ) {
    CF_ERROR("sparse_feature_extractor_and_matcher->setup_reference_frame() fails");
    return false;
  }

  CF_DEBUG("reference_keypoints: %zu", _sparse_feature_extractor_and_matcher->reference_keypoints().size());
  if ( _sparse_feature_extractor_and_matcher->reference_keypoints().empty() ) {
    CF_ERROR("No sparse keypoints extracted");
    return false;
  }

  return true;
}

bool c_frame_registration::estimate_feature_transform(cv::InputArray current_image, cv::InputArray current_mask,
    c_image_transform * current_transform)
{
  // Detect and match features
  if( !create_feature_image(current_image, current_mask, _current_feature_image, _current_feature_mask) ) {
    CF_ERROR("create_feature_image() fails");
    return false;
  }

  if( !_sparse_feature_extractor_and_matcher->match_current_frame(_current_feature_image, _current_feature_mask) ) {
    CF_ERROR("sparse_feature_extractor_and_matcher_->match_current_frame() fails");
    return false;
  }

  // Special processing for FEATURE2D_PLANETARY_DISK
  if ( _sparse_feature_extractor_and_matcher->detector()->type() == FEATURE2D_PLANETARY_DISK ) {
    if ( _sparse_feature_extractor_and_matcher->matched_current_positions().size() < 1 ) {
      CF_ERROR("Planetary disk detection looks failed");
      return false;
    }

    const auto & currentPosition = _sparse_feature_extractor_and_matcher->matched_current_positions().front();
    const auto & referencePosition = _sparse_feature_extractor_and_matcher->matched_reference_positions().front();

    const cv::Vec2f T(currentPosition.x - referencePosition.x, currentPosition.y - referencePosition.y);
    current_transform->set_translation(T);
    if( _options.feature_registration.scale > 0 && _options.feature_registration.scale != 1 ) {
      current_transform->scale_transfrom(1. / _options.feature_registration.scale);
      return true;
    }
  }

  // Generic estimator
  bool transformEstimated =
      estimate_image_transform(current_transform,
          _sparse_feature_extractor_and_matcher->matched_current_positions(),
          _sparse_feature_extractor_and_matcher->matched_reference_positions(),
          _options.feature_registration.estimate_options);
  if( !transformEstimated ) {
    CF_ERROR("estimate_image_transform() fails");
    return false;
  }

  // Special post-processing FEATURE2D_MATCHER_TRIANGLES
  if( _sparse_feature_extractor_and_matcher->matcher_type() == FEATURE2D_MATCHER_TRIANGLES ) {
    if( _options.feature_registration.sp_eps > 0 ) {

      CF_DEBUG("Estimated using %zu point pairs",
          _sparse_feature_extractor_and_matcher->matched_current_positions().size());

      // Get more matches if possible

      const size_t num_referece_keypoints = _sparse_feature_extractor_and_matcher->reference_keypoints().size();
      const size_t num_current_keypoints = _sparse_feature_extractor_and_matcher->current_keypoints().size();
      const size_t available_pts = std::min(num_referece_keypoints, num_current_keypoints);

      if( available_pts > _sparse_feature_extractor_and_matcher->matched_current_positions().size() ) {

        std::vector<cv::Point2f> rpos, rrpos;
        std::vector<cv::Point2f> mrpos, mcpos;

        rpos.reserve(_sparse_feature_extractor_and_matcher->reference_keypoints().size());
        for( const cv::KeyPoint & kp : _sparse_feature_extractor_and_matcher->reference_keypoints() ) {
          rpos.emplace_back(kp.pt);
        }

        if( !current_transform->remap(rpos, rrpos) ) {
          CF_ERROR("current_transform->remap(rpos, rrpos) fails");
          return false;
        }

        const std::vector<cv::KeyPoint> & cpts = _sparse_feature_extractor_and_matcher->current_keypoints();
        const double eps = _options.feature_registration.sp_eps * _options.feature_registration.sp_eps;

        for( int i = 0, ni = (int) rrpos.size(); i < ni; ++i ) {
          const cv::Point2f rrp = rrpos[i];

          double d2min = DBL_MAX;
          int jmin = -1;

          for( int j = 0, nj = (int) cpts.size(); j < nj; ++j ) {
            const cv::Point2f cp = cpts[j].pt;
            const double d2 = (cp.x - rrp.x) * (cp.x - rrp.x) + (cp.y - rrp.y) * (cp.y - rrp.y);
            if( d2 < d2min ) {
              d2min = d2;
              jmin = j;
            }
          }

          if( jmin >= 0 && d2min < eps ) {
            mrpos.emplace_back(rpos[i]);
            mcpos.emplace_back(cpts[jmin].pt);
          }
        }

        transformEstimated =
            estimate_image_transform(current_transform, mcpos, mrpos,
                _options.feature_registration.estimate_options);
        if( !transformEstimated ) {
          CF_ERROR("estimate_image_transform(mcpos, mrpos) fails");
          return false;
        }

        CF_DEBUG("Re-estimated using %zu point pairs", mcpos.size());
      }
    }
  }

  if( _options.feature_registration.scale > 0 && _options.feature_registration.scale != 1 ) {
    current_transform->scale_transfrom(1. / _options.feature_registration.scale);
  }

  return true;
}

bool c_frame_registration::base_remap(const cv::Mat2f & rmap,
    cv::InputArray _src, cv::OutputArray dst,
    cv::InputArray _src_mask, cv::OutputArray dst_mask,
    enum ECC_INTERPOLATION_METHOD interpolation_flags,
    enum ECC_BORDER_MODE border_mode,
    const cv::Scalar & border_value) const
{
  cv::Mat src = _src.getMat();
  cv::Mat src_mask = _src_mask.getMat();

  cv::Size src_size;
  const cv::Scalar * border_value_ptr;

  if ( !src.empty() ) {
    src_size = src.size();
  }
  else if ( !src_mask.empty() ) {
    src_size = src_mask.size();
  }
  else {
    src_size = _current_remap.size();
  }

  if ( dst.needed() || dst_mask.needed() ) {
    if ( _current_remap.size() != src_size ) {
      CF_ERROR("WARNING: src size (%dx%d) and remap size (%dx%d) different",
          src_size.width, src_size.height,
          _current_remap.cols, _current_remap.rows);
    }
  }

  if ( interpolation_flags < 0 ) {
    interpolation_flags = _options.interpolation;
  }

  if ( border_mode >= 0 ) {
    border_value_ptr = &border_value;
  }
  else {
    border_mode = _options.border_mode;
    border_value_ptr = &_options.border_value;
  }

  if( dst.needed() ) {
    cv::remap(src, dst, rmap, cv::noArray(), interpolation_flags,
        border_mode, *border_value_ptr);
  }

  if ( dst_mask.needed() ) {

    if ( src_mask.empty() ) {
      cv::remap(cv::Mat1b(src_size, 255), dst_mask, rmap, cv::noArray(),
          cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar::all(0));
    }
    else if (src_mask.type() != CV_8UC1 )  {
      cv::remap(src_mask, dst_mask, rmap, cv::noArray(),
          cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar::all(0));
    }
    else {
      // reduce mask edge artifacts
      cv::remap(src_mask, dst_mask, rmap, cv::noArray(),
          cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar::all(0));
      cv::erode(dst_mask, dst_mask, morphse33(), cv::Point(-1, -1), 1,
          cv::BORDER_CONSTANT, cv::Scalar::all(255));
    }
  }

  return true;
}

bool c_frame_registration::custom_remap(const cv::Mat2f & rmap,
    cv::InputArray _src, cv::OutputArray dst,
    cv::InputArray _src_mask, cv::OutputArray dst_mask,
    enum ECC_INTERPOLATION_METHOD interpolation_flags,
    enum ECC_BORDER_MODE border_mode,
    const cv::Scalar & border_value) const
{
  return base_remap(rmap,
      _src, dst,
      _src_mask, dst_mask,
      interpolation_flags,
      border_mode,
      border_value);

}


bool c_frame_registration::remap(cv::InputArray src, cv::OutputArray dst,
    cv::InputArray src_mask, cv::OutputArray dst_mask,
    enum ECC_INTERPOLATION_METHOD interpolation_flags,
    enum ECC_BORDER_MODE border_mode,
    const cv::Scalar & border_value) const
{
  return custom_remap(_current_remap,
      src, dst,
      src_mask, dst_mask,
      interpolation_flags,
      border_mode,
      border_value);
}

