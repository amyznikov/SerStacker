/*
 * c_frame_accumulation.cc
 *
 *  Created on: Feb 14, 2021
 *      Author: amyznikov
 */

#include "c_frame_accumulation.h"
#include <core/ssprintf.h>
#include <core/debug.h>

template<>
const c_enum_member* members_of<FRAME_ACCUMULATION_METHOD>()
{
  static const c_enum_member members[] = {
      { FRAME_ACCUMULATION_CANVAS_DRIZZLE, "CANVAS_DRIZZLE", "" },
      { FRAME_ACCUMULATION_LAPLACIAN_FOCUS_STACKING, "LAPLACIAN_FOCUS_STACKING", "" },
      { FRAME_ACCUMULATION_CANVAS_DRIZZLE },
  };
  return members;
}


c_frame_accumulation::sptr create_frame_accumulation(const c_frame_accumulation_options & opts)
{
  switch (opts.method)
  {
    case FRAME_ACCUMULATION_CANVAS_DRIZZLE:
      return c_frame_accumulation::sptr(new c_canvas_drizzle_frame_accumulation(opts.drizzle));
    case FRAME_ACCUMULATION_LAPLACIAN_FOCUS_STACKING:
      return c_frame_accumulation::sptr(new c_laplacian_focus_stacking_frame_accumulation(
          opts.laplacian_focus_stacking));
  }

  return nullptr;
}

bool serialize_frame_accumulation_options(c_config_setting section, bool save, c_frame_accumulation_options & opts)
{
  SERIALIZE_OPTION(section, save, opts, method);

  if ( auto group = SERIALIZE_GROUP(section, save, "drizzle") ) {
    serialize_canvas_drizzle_options(group, save, opts.drizzle);
  }
  if ( auto group = SERIALIZE_GROUP(section, save, "laplacian_focus_stacking") ) {
    serialize_laplacian_pyramid_focus_stacking_options(group, save, opts.laplacian_focus_stacking);
  }

  return true;
}
