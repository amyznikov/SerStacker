/*
 * c_image_input_source.cc
 *
 *  Created on: Dec 15, 2023
 *      Author: amyznikov
 */

#include "c_image_input_source.h"
#include "c_video_frame.h"
#include <core/io/c_input_options.h>
#include <core/io/load_image.h>
#include <core/proc/bad_pixels.h>
#include <core/ssprintf.h>
#include <core/readdir.h>
#include <mutex>
#include <core/debug.h>


c_image_input_source::c_image_input_source(const std::string & filename) :
  base(filename)
{
}

bool c_image_input_source::read(c_data_frame::sptr & output_frame)
{
  if( !is_open() ) {
    errno = EBADF;
    return false;
  }

  c_video_frame * f = dynamic_cast<c_video_frame*>(output_frame.get());
  if( !f ) {
    output_frame.reset(f = new c_video_frame());
  }

  if( !((base*) this)->read(f->_input_image, f->_input_mask, &f->_colorid, &f->_bpc) ) {
    f->_input_image.release();
    f->_input_mask.release();
    CF_ERROR("input_source_->read() fails");
    return false;
  }

//  CF_DEBUG("c_image_input_source::read: f->bpc=%d", f->_bpc);

  // FIXME: This is temporary hack until all mask receivers will fixed to support analog masks
//  if ( !f->_input_mask.empty() && f->_input_mask.depth() != CV_8U ) {
//    cv::compare(f->_input_mask, cv::Scalar::all(0), f->_input_mask, cv::CMP_NE);
//  }

  if( (f->_has_color_matrix = has_color_matrix()) ) {
    f->_color_matrix = color_matrix();
  }

  if ( _input_options ) {

    const c_video_input_options & opts = _input_options->video;

    if( opts.filter_bad_pixels && opts.bad_pixels_variation_threshold > 0 ) {
      median_filter_bad_pixels(f->_input_image, opts.bad_pixels_variation_threshold,
          f->_colorid);
    }

    if( is_bayer_pattern(f->_colorid) ) {
      // In debayer() the DEBAYER_SP reduces the image size twice because of 2x2 binning
      debayer(f->_input_image, f->_input_image, f->_colorid, opts.debayer_method);
      if ( !f->_input_mask.empty() && f->_input_mask.size() != f->_input_image.size() ) {
        cv::resize(f->_input_mask, f->_input_mask, f->_input_image.size(), 0, 0, cv::INTER_NEAREST);
      }
    }
  }

  f->cleanup();

  return true;
}


///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
