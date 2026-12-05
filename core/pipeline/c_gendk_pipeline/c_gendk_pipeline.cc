/*
 * c_gendk_pipeline.cc
 *
 *  Created on: Oct 27, 2026
 *      Author: amyznikov
 */

#include "c_gendk_pipeline.h"
#include <core/ssprintf.h>
#include <core/readdir.h>
#include <chrono>
#include <thread>

static std::string createTimestamp()
{
  struct timespec t;
  struct tm *tm;

  int year, month, day, hour, min, sec;

  clock_gettime(CLOCK_REALTIME, &t);
  tm = gmtime(&t.tv_sec);

  year = tm->tm_year + 1900;
  month = tm->tm_mon + 1;
  day = tm->tm_mday;
  hour = tm->tm_hour;
  min = tm->tm_min;
  sec = tm->tm_sec;

  return ssprintf("%0.4d%0.2d%0.2d_%0.2d%0.2d%0.2d_GMT",
      year, month, day, hour, min, sec);
}

static const char * depth2suffix(int depth)
{
  switch(depth)
  {
    case CV_8U: return ".8U";
    case CV_8S:return ".8S";
    case CV_16U:return ".16U";
    case CV_16S:return ".16S";
    case CV_32S:return ".32S";
    case CV_32F:return ".32F";
    case CV_64F:return ".64F";
    case CV_16F:return ".16F";
#if CV_VERSION_MAJOR >= 5
    case CV_16BF:return ".16BF";
    case CV_Bool:return ".Bool";
    case CV_64U:return ".64U";
    case CV_64S:return ".64S";
    case CV_32U:return ".32U";
#endif
  }

  return "";
}

c_gendk_pipeline::c_gendk_pipeline(const std::string & name,
    const c_input_sequence::sptr & input_sequence) :
    base(name, input_sequence)
{
}

const std::string & c_gendk_pipeline::get_class_name() const
{
  return class_name();
}

const std::string & c_gendk_pipeline::class_name()
{
  static const std::string _class_name = "gendk";
  return _class_name;
}

const std::string & c_gendk_pipeline::tooltip()
{
  static const std::string _tooltip =
      "<strong>c_gendk_pipeline.</strong><br>"
      "Average input frames, useful for generating darks<br>";
  return _tooltip;
}

bool c_gendk_pipeline::serialize(c_config_setting settings, bool save)
{
  c_config_setting section, subsection;

  if ( !base::serialize(settings, save)) {
    return false;
  }

  if( (section = SERIALIZE_GROUP(settings, save, "input_options")) ) {
    SERIALIZE_OPTION(section, save, _input_options, start_frame_index);
    SERIALIZE_OPTION(section, save, _input_options, max_input_frames);
  }

  if( (section = SERIALIZE_GROUP(settings, save, "output_options")) ) {
    SERIALIZE_OPTION(section, save, _output_options, output_directory);
    SERIALIZE_OPTION(section, save, _output_options, output_file_name);
    SERIALIZE_OPTION(section, save, _output_options, save_normalized);
    SERIALIZE_OPTION(section, save, _output_options, save_raw);
    SERIALIZE_OPTION(section, save, _output_options, append_timestamp);
    SERIALIZE_OPTION(section, save, _output_options, append_imagesize);
  }

  return true;
}

const c_ctlist<c_gendk_pipeline> & c_gendk_pipeline::getcontrols()
{
  static const c_ctlist<this_class> _ctls = []() {

    c_ctlist<this_class> ctls;
    c_ctlbind_context<this_class> ctx;

    ctlbind_expandable_group(ctls, "1. Input options",
        [&, ctx = ctx(&this_class::_input_options)]() {
          ctlbind(ctls, "start_frame", CTL_CONTEXT(ctx, start_frame_index), "");
          ctlbind(ctls, "max_input_frames", CTL_CONTEXT(ctx, max_input_frames), "");
        });

    ctlbind_expandable_group(ctls, "2. Output options",
        [&, ctx = ctx(&this_class::_output_options)]() {
          ctlbind(ctls, as_base<c_image_processing_pipeline_output_options>(ctx));
          ctlbind(ctls, "output file name:", CTL_CONTEXT(ctx, output_file_name));
          ctlbind(ctls, "save normalized:", CTL_CONTEXT(ctx, save_normalized));
          ctlbind(ctls, "save raw:", CTL_CONTEXT(ctx, save_raw));
          ctlbind(ctls, "append timestamp:", CTL_CONTEXT(ctx, append_timestamp));
          ctlbind(ctls, "append imagesize:", CTL_CONTEXT(ctx, append_imagesize));
        });

    return ctls;
  }();

  return _ctls;
}

bool c_gendk_pipeline::copy_parameters(const base::sptr & dst) const
{
  if ( !base::copy_parameters(dst) ) {
    CF_ERROR("c_gendk_pipeline::base::copyParameters() fails");
    return false;
  }

  this_class::sptr p = std::dynamic_pointer_cast<this_class>(dst);
  if( !p ) {
    CF_ERROR("std::dynamic_pointer_cast<this_class=%s>(dst) fails",
        get_class_name().c_str());
    return false;
  }

  p->_input_options = this->_input_options;
  p->_output_options = this->_output_options;

  return true;
}

std::string c_gendk_pipeline::generate_output_file_name(const cv::Mat & avgimg, const std::string & ssuffix) const
{
  std::string output_file_name =
      _output_options.output_file_name;

  const std::string imgsz = _output_options.append_imagesize ?
      ssprintf(".%dx%d", avgimg.cols, avgimg.rows) : std::string("");

  const std::string ts = _output_options.append_timestamp ?
      ssprintf(".%s", _timestamp.c_str()) : std::string("");

  if( output_file_name.empty() ) {
    output_file_name =
        ssprintf("%s/%s%s%s%s.fits",
            _output_path.c_str(),
            csequence_name(),
            ts.c_str(),
            imgsz.c_str(),
            ssuffix.c_str());
  }
  else {

    std::string path, name, suffix;

    split_pathfilename(_output_options.output_file_name, &path, &name, &suffix);

    if( path.empty() ) {
      path = _output_path;
    }
    else if( !is_absolute_path(path) ) {
      path = ssprintf("%s/%s", _output_path.c_str(), path.c_str());
    }

    if( name.empty() ) {
      name = ssprintf("%s", csequence_name());
    }
    if( suffix.empty() || suffix.back() == '.' ) {
      suffix = ".fits";
    }

    output_file_name =
        ssprintf("%s/%s%s%s%s%s",
            path.c_str(),
            name.c_str(),
            ts.c_str(),
            imgsz.c_str(),
            ssuffix.c_str(),
            suffix.c_str());
  }

  return output_file_name;
}

bool c_gendk_pipeline::get_display_image(cv::OutputArray display_frame, cv::OutputArray display_mask)
{
  return _average.compute(display_frame, display_mask);
}

bool c_gendk_pipeline::initialize_pipeline()
{
  cleanup_pipeline();

  if ( !base::initialize_pipeline() ) {
   CF_ERROR("c_camera_calibration_pipeline: base::initialize() fails");
   return false;
 }

  _output_path = create_output_path(_output_options.output_directory);
  _timestamp = createTimestamp();
  _average.clear();

  return true;
}

void c_gendk_pipeline::cleanup_pipeline()
{
  base::cleanup_pipeline();
  _average.clear();
}

bool c_gendk_pipeline::run_pipeline()
{
  CF_DEBUG("ENTER");

  if( !_input_sequence ) {
    CF_ERROR("No input_sequence provided, can not run");
    return false;
  }

  if( !_input_sequence->open() ) {
    CF_ERROR("input_sequence_->open() fails");
    return false;
  }

  const bool is_live_sequence = _input_sequence->is_live();
  if( is_live_sequence ) {
    _total_frames = INT_MAX;
  }
  else {

    const int start_pos = std::max(_input_options.start_frame_index, 0);

    const int end_pos = _input_options.max_input_frames < 1 ?
        _input_sequence->size() : std::min(_input_sequence->size(),
            _input_options.start_frame_index + _input_options.max_input_frames);

    _total_frames = end_pos - start_pos;

    if( _total_frames < 1 ) {
      CF_ERROR("INPUT ERROR: Number of frames to process = %d is less than 1\n"
          "start_pos=%d end_pos=%d input_sequence_->size()=%d max_input_frames=%d is_live_sequence=%d",
          _total_frames,
          start_pos,
          end_pos,
          _input_sequence->size(),
          _input_options.max_input_frames,
          is_live_sequence);
      return false;
    }

    if( !_input_sequence->seek(start_pos) ) {
      CF_ERROR("ERROR: input_sequence_->seek(start_pos=%d) fails", start_pos);
      return false;
    }
  }

  set_status_msg("RUNNING ...");

  int input_depth = -1;

  cv::Mat _current_image, _current_mask;
  int last_bpp = 0;
  int last_depth = -1;

  _processed_frames = 0;
  _accumulated_frames = 0;
  for( ; _processed_frames < _total_frames; ++_processed_frames, on_frame_processed() ) {

    if( canceled() ) {
      break;
    }

    if( !_input_sequence->read(_current_image, _current_mask) ) {
      CF_DEBUG("_input_sequence->read() fails");
      return false;
    }

    if( canceled() ) {
      break;
    }

    last_bpp = _input_sequence->bpp();
    last_depth = _current_image.depth();

    if( !_average.add(_current_image, _current_mask) ) {
      CF_ERROR("_average.add() fails.\n");
      break;
    }
    ++_accumulated_frames;

    if( canceled() ) {
      break;
    }

    if( !is_live_sequence ) {
      // give chance to GUI thread to call get_display_image()
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  if( _average.accumulated_frames() > 0 ) {

    cv::Mat avgimage;
    if( !_average.compute(avgimage, cv::noArray()) ) {
      CF_ERROR("_average.compute() fails");
      return false;
    }

//    bool save_normalized = true;

    if ( _output_options.save_raw ) {
      cv::Mat dk;
      if ( last_depth >= 0 && last_depth != avgimage.depth() ) {
        avgimage.convertTo(dk, last_depth);
      }
      else {
        dk = avgimage;
      }

      const std::string outfilename =
          generate_output_file_name(avgimage, depth2suffix(dk.depth()));

      CF_DEBUG("Saving %s ...", outfilename.c_str());

      if( !save_image(dk, cv::noArray(), outfilename) ) {
        CF_ERROR("save_image() fails for %s", outfilename.c_str());
        return false;
      }
    }

    if( _output_options.save_normalized && last_bpp > 0 ) {
      cv::Mat dk;
      cv::multiply(avgimage, cv::Scalar::all(1. / ((1U << last_bpp) - 1U)), dk);

      const std::string outfilename =
          generate_output_file_name(avgimage, std::string(".normalized") + depth2suffix(dk.depth()));

      CF_DEBUG("Saving %s ...", outfilename.c_str());

      if( !save_image(dk, cv::noArray(), outfilename) ) {
        CF_ERROR("save_image() fails for %s", outfilename.c_str());
        return false;
      }
    }
  }

  CF_DEBUG("LEAVE");
  return true;
}

