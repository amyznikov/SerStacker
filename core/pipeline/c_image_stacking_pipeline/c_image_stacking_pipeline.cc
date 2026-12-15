/*
 * c_stacking_pipeline.cc
 *
 *  Created on: Jan 12, 2021
 *      Author: amyznikov
 */

#include "c_image_stacking_pipeline.h"
#include <core/settings/opencv_settings.h>
#include <core/settings/camera_settings.h>
#include <core/proc/feature2d/feature2d_settings.h>
#include <core/proc/sharpness_measure/c_laplacian_sharpness_measure.h>
#include <core/proc/estimate_noise.h>
#include <core/proc/extract_channel.h>
#include <core/proc/unsharp_mask.h>
#include <core/proc/autoclip.h>
#include <core/proc/flow2HSV.h>
#include <core/proc/run-loop.h>
#include <core/proc/normalize.h>
#include <core/proc/inpaint.h>
#include <core/proc/reduce_channels.h>
#include <core/proc/fft.h>
#include <core/proc/focus.h>
#include <core/proc/upscale_remap.h>
#include <core/io/save_image.h>
#include <core/io/load_image.h>
#include <core/readdir.h>
#include <core/get_time.h>
#include <core/ssprintf.h>
#include <core/io/c_stdio_file.h>
#include <core/debug.h>

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


template<>
const c_enum_member* members_of<c_image_stacking_pipeline::STACKING_STAGE>()
{
  static const c_enum_member members[] = {
      { c_image_stacking_pipeline::stacking_stage_idle, "idle", "idle" },
      { c_image_stacking_pipeline::stacking_stage_initialize, "initialize", "initialize" },
      { c_image_stacking_pipeline::stacking_stage_select_master_frame_index, "select_master_frame_index", "select master frame index" },
      { c_image_stacking_pipeline::stacking_stage_generate_reference_frame, "generate_reference_frame", "generate reference frame" },
      { c_image_stacking_pipeline::stacking_stage_in_progress, "stacking_in_progress", "stacking in progress" },
      { c_image_stacking_pipeline::stacking_stage_finishing, "finishing", "finishing" },
      { c_image_stacking_pipeline::stacking_stage_idle },
  };

  return members;
}

template<class RootObjectType>
static void ctlbind_image_registration_options(c_ctlist<RootObjectType> & ctls, const c_ctlbind_context<RootObjectType, c_image_registration_options> & ctx)
{
  using S  = c_image_registration_options;

  ctlbind(ctls, "Motion Type:", ctx(&S::motion_type), "");
  // ctlbind(ctls, "Interpolation:", ctx(&S::interpolation), "");
  // ctlbind(ctls, "Border Mode:", ctx(&S::border_mode), "");
  // ctlbind(ctls, "Border Value:", ctx(&S::border_value), "");

  //ctlbind(ctls, "ECC Registration Channel:", ctx(&S::ecc_registration_channel), "");
  //ctlbind(ctls, "Compute and Compensate Turbulent Flow:", ctx(&S::accumulate_and_compensate_turbulent_flow), "");
  //ctlbind(ctls, "Max Input frames:", ctx(&S::max_frames_to_generate_master_frame), "Max input frames used to generate master frame");

  //  ctlbind_expandable_group(ctls, "Camera Matrix", ""); //  (_this->_master_options.registration.motion_type == IMAGE_MOTION_EPIPOLAR_DEROTATION));
  //    //  PIPELINE_CTL_CAMERA_INTRINSICS(ctrls, _master_options.registration.feature_registration.estimate_options.epipolar_derotation.camera_intrinsics);
  //  ctlbind_end_group(ctls);

  ctlbind(ctls, "Enable Phase Correlate", ctx(&S::enable_phase_correlate), "");
  ctlbind(ctls, "Enable Feature Registration", ctx(&S::enable_feature_registration), "");
  ctlbind(ctls, "Enable ECC Registration", ctx(&S::enable_ecc_registration), "");
  ctlbind(ctls, "Enable ECCFlow Registration", ctx(&S::enable_eccflow_registration), "");

  ctlbind_expandable_group(ctls, "Phase Correlate", "");
    ctlbind(ctls, "min_rotation_score [0..1]",  ctx(&S::phase_correlate_min_rotation_score),
        "Minimal acceptable rotation correlation score to accept frame");
    ctlbind(ctls, "min_translation_score [0..1]",  ctx(&S::phase_correlate_min_translation_score),
        "Minimal acceptable translation correlation score to accept frame");
    ctlbind_group(ctls, ctx(&S::enable_phase_correlate));
    ctlbind(ctls, ctx(&S::phase_correlate));
    ctlbind_end_group(ctls);
  ctlbind_end_group(ctls);

  ctlbind_expandable_group(ctls, "Feature Registration Options", "");
    ctlbind_group(ctls, ctx(&S::enable_feature_registration));
    //ctlbind(ctls, "", ctx(&S::feature_registration), "");
    //ctlbind_expandable_group(ctls, "Registration Options...");
    ctlbind_sparse_feature_registration_options(ctls,ctx(&S::feature_registration));
    //ctlbind_end_group(ctls);
    ctlbind_end_group(ctls);
  ctlbind_end_group(ctls);

  ctlbind_expandable_group(ctls, "ECC Registration Options", "");
    ctlbind_group(ctls, ctx(&S::enable_ecc_registration));
    ctlbind(ctls, ctx(&S::ecc));
    ctlbind_end_group(ctls);
  ctlbind_end_group(ctls);

  ctlbind_expandable_group(ctls, "ECC Flow Registration Options", "");
    ctlbind_group(ctls, ctx(&S::enable_eccflow_registration));
    ctlbind(ctls, ctx(&S::eccflow));
    ctlbind_end_group(ctls);
  ctlbind_end_group(ctls);
}


template<class RootObjectType>
static void ctlbind_master_frame_generation_options(c_ctlist<RootObjectType> & ctls,
    const c_ctlbind_context<RootObjectType, c_image_stacking_master_options> & ctx)
{
  using S = c_image_stacking_master_options;

  ctlbind(ctls, "Generate Master Frame:", ctx(&S::generate_master_frame), "");
  ctlbind(ctls, ctx(&S::master_selection));
  ctlbind(ctls, "apply_input_image_processor", ctx(&S::apply_input_image_processor), "");
  //ctlbind(ctls, "master_channel", ctx(&S::master_channel), "");
  ctlbind(ctls, "unsharp_sigma", ctx(&S::unsharp_sigma), "Set positive value to apply unsharp mask to master frame");
  ctlbind(ctls, "unsharp_alpha", ctx(&S::unsharp_alpha), "Set positive value to apply unsharp mask to master frame");

  ctlbind_expandable_group(ctls, "Master Frame Generation", ctx(&S::generate_master_frame), ""); //  _this->_master_options.generate_master_frame);
    ctlbind(ctls, "Save Generated Master Frame:", ctx(&S::save_master_frame), ""); //  _this->_master_options.generate_master_frame);
    ctlbind(ctls, "Stop after master generation:", ctx(&S::stop_after_master_frame_generation), "Finish pipeline after master frame generation" ); //   _this->_master_options.generate_master_frame);
    ctlbind(ctls, "Max Input frames:", ctx(&S::max_frames_to_generate_master_frame), "Max input frames used to generate master frame");

    //ctlbind(ctls, ctx(&S::registration));
    ctlbind_image_registration_options(ctls, ctx(&S::registration));

    ctlbind_menu_button(ctls, "Options...", ctx);
      ctlbind_item(ctls, "Copy registration options to clipboard", ctx, [](c_image_stacking_master_options * opts) {
        return ctlbind_copy_config_to_clipboard("c_image_registration_options", opts->registration), false;
      });
      ctlbind_item(ctls, "Paste registration options from clipboard", ctx, [](c_image_stacking_master_options * opts) {
        return ctlbind_paste_config_from_clipboard("c_image_registration_options", &opts->registration);
      });

  ctlbind_end_group(ctls);
}

template<class RootObjectType>
static inline void ctlbind_stack_registration_options(c_ctlist<RootObjectType> & ctls, const c_ctlbind_context<RootObjectType, c_image_stacking_options> & ctx)
{
  using S = c_image_stacking_options;

  ctlbind(ctls, "Enable stack registration", ctx(&S::enable_registration), "");
  ctlbind_group(ctls, ctx(&S::enable_registration));
    // ctlbind(ctls, ctx(&S::registration));
    ctlbind_image_registration_options(ctls, ctx(&S::registration));

    ctlbind_menu_button(ctls, "Options...", ctx);
      ctlbind_item(ctls, "Copy registration options to clipboard", ctx, [](c_image_stacking_options * opts) {
        return ctlbind_copy_config_to_clipboard("c_image_registration_options", opts->registration), false;
      });
      ctlbind_item(ctls, "Paste registration options from clipboard", ctx, [](c_image_stacking_options * opts) {
        return ctlbind_paste_config_from_clipboard("c_image_registration_options", &opts->registration);
      });
  ctlbind_end_group(ctls);
}

template<class RootObjectType>
static void ctlbind(c_ctlist<RootObjectType> & ctls, const c_ctlbind_context<RootObjectType,
    c_image_stacking_frame_accumulation_options> & ctx)
{
  using S = c_image_stacking_frame_accumulation_options;

  ctlbind(ctls, ctx(&S::drizzle));

  //  ctlbind_expandable_group(ctls, "Drizzle Options...", "");
  //  ctlbind(ctls, "Acc. Method:", ctx(&S::drizzle.method));
  //    ctlbind(ctls, "Drizzle scale:", ctx(&S::drizzle_scale));
  //    ctlbind(ctls, "Drop scale:", ctx(&S::drizzle_drop_scale));
  //  ctlbind_end_group(ctls);

  ctlbind_expandable_group(ctls, "Sharpness measure", "");
    ctlbind(ctls, ctx(&S::sharpness_measure));

    ctlbind_menu_button(ctls, "Options...", ctx);
      ctlbind_item(ctls, "Copy c_local_variance_map_options to clipboard", ctx, [](c_image_stacking_frame_accumulation_options * opts) {
        return ctlbind_copy_config_to_clipboard("c_local_variance_map_options", opts->sharpness_measure), false;
      });
      ctlbind_item(ctls, "Paste c_local_variance_map_options from clipboard", ctx, [](c_image_stacking_frame_accumulation_options * opts) {
        return ctlbind_paste_config_from_clipboard("c_local_variance_map_options", &opts->sharpness_measure);
      });

  ctlbind_end_group(ctls);

//  ctlbind_expandable_group(ctls, "focus_stack", "");
//    ctlbind(ctls, ctx(&S::fs));
//  ctlbind_end_group(ctls);
}

template<class RootObjectType>
static void ctlbind(c_ctlist<RootObjectType> & ctls, const c_ctlbind_context<RootObjectType, c_eccflow_output_frame_writer_options> & ctx)
{
  using S = c_eccflow_output_frame_writer_options;
  ctlbind(ctls, as_base<c_output_frame_writer_options>(ctx));
  ctlbind(ctls, "hsv_max_motion", ctx(&S::hsv_max_motion),  "");
}

const c_ctlist<c_image_stacking_pipeline> & c_image_stacking_pipeline::getcontrols()
{
  static c_ctlist<this_class> ctls;
  if ( ctls.empty() ) {
    c_ctlbind_context<this_class> ctx;

    ////////
    ctlbind_expandable_group(ctls, "1. Input options",
        [&, cctx = ctx(&this_class::_input_options)]() {
          ctlbind(ctls, as_base<c_image_stacking_pipeline_base_input_options>(cctx));
          ctlbind_expandable_group(ctls, "Streak checker...", [&]() {
            ctlbind(ctls, "Enable Streak checker",  CTL_CONTEXT(cctx,  enable_streak_checker));
            ctlbind(ctls, CTL_CONTEXT(cctx,  streak_checker));
          });
          ctlbind(ctls, "Gray channel:",  CTL_CONTEXT(cctx,  gray_channel));
        });

    ////////
    ctlbind_expandable_group(ctls, "2. ROI options", "");
      ctlbind(ctls, ctx(&this_class::_roi_selection_options));
    ctlbind_end_group(ctls);

//    ////////
//    ctlbind_expandable_group(ctls, "3. Upscale options",
//        [&, cctx = ctx(&this_class::_upscale_options)]() {
//          ctlbind(ctls, "Upscale:", CTL_CONTEXT(cctx, upscale), "");
//        });

    ////////
    ctlbind_expandable_group(ctls, "4. Frame Registration", "");
      ctlbind_expandable_group(ctls, "4.1 Master Frame",
          [&, cctx = ctx(&this_class::_master_options)]() {
            ctlbind_master_frame_generation_options(ctls,  cctx);
      });
      ctlbind_expandable_group(ctls, "4.2 Stack Registration",
          [&, cctx = ctx(&this_class::_stack_options)]() {
            ctlbind_stack_registration_options(ctls, cctx);
      });
      ctlbind_expandable_group(ctls, "Camera Matrix",
          [&, cctx = ctx(&this_class::_camera_intrinsics)]() {
            ctlbind(ctls, "",  cctx, "Applied for Epipolar geometry only");
      });
    ctlbind_end_group(ctls);


    ////////
    ctlbind_expandable_group(ctls, "5. Frame accumulation", "");
      ctlbind_expandable_group(ctls, "Master Frame accumulation",
          ctx(&this_class::_master_options)(&c_image_stacking_master_options::generate_master_frame),
          [&, cctx = ctx(&this_class::_master_options)]() {
            ctlbind(ctls, CTL_CONTEXT(cctx, accumulation));
          });
      ctlbind_expandable_group(ctls, "Stack Frame accumulation",
          [&, cctx = ctx(&this_class::_stack_options)]() {
            ctlbind(ctls, CTL_CONTEXT(cctx, accumulation));
          });
    ctlbind_end_group(ctls);


    ////////
    ctlbind_expandable_group(ctls, "6. Image processing",
        [&, cctx = ctx(&this_class::_image_processing_options)]() {
          ctlbind(ctls, "feature_image_processor", CTL_CONTEXT(cctx, feature_image_processor), "");
          ctlbind(ctls, "ecc_image_processor", CTL_CONTEXT(cctx, ecc_image_processor), "");
          ctlbind(ctls, "aligned_image_processor", CTL_CONTEXT(cctx, aligned_image_processor), "");
          // ctlbind(ctls, "incremental_frame_processor", CTL_CONTEXT(cctx, incremental_frame_processor), "");
          ctlbind(ctls, "accumulated_image_processor", CTL_CONTEXT(cctx, accumulated_image_processor), "");
        });

    ////////
    ctlbind_expandable_group(ctls, "7. Output options",
        [&, cctx = ctx(&this_class::_output_options)]() {

          ctlbind(ctls, "display_type", CTL_CONTEXT(cctx, default_display_type), "display_type");
          ctlbind_browse_for_directory(ctls, "output_directory",CTL_CONTEXT(cctx, output_directory), "output_directory");
          ctlbind_browse_for_existing_file(ctls, "output_file_name",CTL_CONTEXT(cctx, output_file_name), "output_file_name");

          ctlbind(ctls, "Save substacks", CTL_CONTEXT(cctx, save_substacks), "Enable save substacks every substack_frames");
          ctlbind(ctls, "Save Preprocessed Frames",CTL_CONTEXT(cctx, save_preprocessed_frames), "");
          ctlbind(ctls, "Save Feature Frames",CTL_CONTEXT(cctx, save_feature_frames), "save_feature_frames");
          ctlbind(ctls, "Save ECC Frames",CTL_CONTEXT(cctx, save_ecc_frames), "save_ecc_frames");
          ctlbind(ctls, "Save Aligned Frames",CTL_CONTEXT(cctx, save_aligned_frames), "");
          ctlbind(ctls, "Save Aligned Weights",CTL_CONTEXT(cctx, save_aligned_weights), "");
          ctlbind(ctls, "Save Aligned Remap",CTL_CONTEXT(cctx, save_aligned_remap), "");
          ctlbind(ctls, "Save ACC",CTL_CONTEXT(cctx, save_acc), "");
          ctlbind(ctls, "Save ACCM",CTL_CONTEXT(cctx, save_accm), "");
          ctlbind(ctls, "Save ACCW",CTL_CONTEXT(cctx, save_accw), "");
          ctlbind(ctls, "Save Incremental Frames",CTL_CONTEXT(cctx, save_incremental_frames), "");
          ctlbind(ctls, "Save eccflow maps",CTL_CONTEXT(cctx, save_eccflow_frames), "");
          ctlbind(ctls, "Save sparse matches video",CTL_CONTEXT(cctx, save_sparse_matches_video), "");
          ctlbind(ctls, "Save sparse matches blend",CTL_CONTEXT(cctx, save_sparse_match_blend_frames), "");

          ctlbind_expandable_group(ctls, "Save SubStacks ..", CTL_CONTEXT(cctx, save_substacks));
            ctlbind(ctls, "substack_frames", CTL_CONTEXT(cctx, substack_frames),
                "Save substack every substack_frames accumulated and reset accumulator");
            ctlbind(ctls, "max_translation", CTL_CONTEXT(cctx, max_substack_translation),
                "Max translation between frames between subrask flush");
            ctlbind(ctls, CTL_CONTEXT(cctx, substack_output_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save Preprocessed Frames", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_preprocessed_video_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save Feature Frames", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_feature_video_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save ECC Frames", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_ecc_video_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save Aligned Frames", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_aligned_video_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save Aligned Weights", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_aligned_weights_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save Aligned Remap", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_aligned_remap_options));
          ctlbind_end_group(ctls);


          ctlbind_expandable_group(ctls, "Save ACC", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_acc_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save ACCM", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_accm_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save ACCW", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_accw_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save Incremental Frames", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_incremental_video_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save Incremental Weigths", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_incremental_weigths_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save eccflow maps", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_eccflow_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save sparse matches video", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_sparse_matches_video_options));
          ctlbind_end_group(ctls);

          ctlbind_expandable_group(ctls, "Save sparse matches blend", "");
            ctlbind(ctls,CTL_CONTEXT(cctx, output_sparse_match_blend_options));
          ctlbind_end_group(ctls);
      });
  }

  return ctls;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

namespace {

c_frame_registration::image_preprocessor_function create_image_preprocessor(const c_image_processor::sptr &processor)
{
  c_frame_registration::image_preprocessor_function preprocessor_func;
  if( processor ) {
    preprocessor_func = [processor](cv::InputOutputArray image, cv::InputOutputArray mask) {
      processor->process(image, mask);
    };
  }

  return preprocessor_func;
}

static cv::Rect computeNewBoundingBox(const c_image_transform::sptr & current_transform,
    const cv::Size & current_src_image_size)
{
  const std::vector<cv::Point2f> current_image_corners = {
      cv::Point2f(0, 0),
      cv::Point2f(current_src_image_size.width, 0),
      cv::Point2f(current_src_image_size.width, current_src_image_size.height),
      cv::Point2f(0, current_src_image_size.height)
  };

  std::vector<cv::Point2f> ref_corners;
  current_transform->forward_remap(current_image_corners, ref_corners);
  return cv::minAreaRect(ref_corners).boundingRect();
}

}



///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

c_image_stacking_pipeline::c_image_stacking_pipeline(const std::string & name,
    const c_input_sequence::sptr & input_sequence) :
    base(name, input_sequence)
{
  _master_options.master_selection.input_sequence = input_sequence.get();
  if( input_sequence && input_sequence->sources().size() > 0 ) {
    set_master_source(input_sequence->source(0)->filename());
    set_master_frame_index(0);
  }
}

c_image_stacking_pipeline::~c_image_stacking_pipeline()
{
  cancel(true);
}

const std::string & c_image_stacking_pipeline::get_class_name() const
{
  return class_name();
}

const std::string & c_image_stacking_pipeline::class_name()
{
  static const std::string _classname = "image_stacking";
  return _classname;
}

const std::string & c_image_stacking_pipeline::tooltip()
{
  static const std::string _tooltip =
      "<strong>c_image_stacking_pipeline.</strong><br>"
      "Generic pipeline for image stacking<br>";
  return _tooltip;
}


bool c_image_stacking_pipeline::initialize()
{
  if ( !base::initialize() ) {
    CF_ERROR("c_image_stacking_pipeline::base::initialize() fails");
    return false;
  }

  _presets.emplace_back("Planetary Disk Stacking");
  _presets.emplace_back("Lunar Closeup");
  _presets.emplace_back("Deep Sky");

  return true;
}

bool c_image_stacking_pipeline::preset(const std::string & preset_name)
{
  if ( preset_name == "Planetary Disk Stacking" ) {
    _master_options.master_selection.master_selection_method = master_frame_best_of_100_in_middle;
    _master_options.generate_master_frame = false;
    _master_options.unsharp_sigma = 1;
    _master_options.unsharp_alpha = 0;

    _master_options.registration.motion_type = IMAGE_MOTION_TRANSLATION;
    _master_options.registration.enable_feature_registration = false;
    _master_options.registration.enable_ecc_registration = true;
    _master_options.registration.ecc.ecch.method = ECC_ALIGN_INVERSE_COMPOSITIONAL_LM;
    _master_options.registration.enable_eccflow_registration = false;

//    _master_options.accumulation.accumulation_method = frame_accumulation_weighted_average;
//    _stack_options.accumulation.accumulation_method = frame_accumulation_weighted_average;
    _master_options.accumulation.enabled = true;
    _master_options.accumulation.drizzle.drizzleMethod = DRIZZLE_RGB;
    _master_options.accumulation.drizzle.dropSize = 1.0;
    _master_options.accumulation.drizzle.drizzleScale = DRIZZLE_SCALE_10x;

    _stack_options.registration.motion_type = IMAGE_MOTION_TRANSLATION;
    _stack_options.registration.enable_feature_registration = false;
    _stack_options.registration.enable_ecc_registration = true;
    _stack_options.registration.ecc.ecch.method = ECC_ALIGN_INVERSE_COMPOSITIONAL_LM;

    _stack_options.registration.enable_eccflow_registration = true;
    _stack_options.registration.eccflow.downscale_method = ECCFlowDownscalePyramid;
    _stack_options.registration.eccflow.support_scale = 4;
    _stack_options.registration.eccflow.max_pyramid_level = 3;

    _stack_options.accumulation.enabled = true;
    _stack_options.accumulation.drizzle.drizzleMethod = DRIZZLE_RGB;
    _stack_options.accumulation.drizzle.dropSize = 1.0;
    _stack_options.accumulation.drizzle.drizzleScale = DRIZZLE_SCALE_10x;

    // _upscale_options.upscale = frame_upscale_none;
    return true;
  }

  if ( preset_name == "Lunar Closeup" ) {
    _master_options.master_selection.master_selection_method = master_frame_best_of_100_in_middle;
    _master_options.generate_master_frame = true;
    _master_options.unsharp_sigma = 1;
    _master_options.unsharp_alpha = 0.9;

    _master_options.registration.motion_type = IMAGE_MOTION_TRANSLATION;
    _master_options.registration.enable_feature_registration = true;
    _master_options.registration.feature_registration.sparse_feature_extractor_and_matcher.detector.type = SPARSE_FEATURE_DETECTOR_AKAZE;
    _master_options.registration.feature_registration.sparse_feature_extractor_and_matcher.detector.akaze.descriptor_type = AKAZEDescriptorType::DESCRIPTOR_MLDB_UPRIGHT;
    _master_options.registration.feature_registration.sparse_feature_extractor_and_matcher.matcher.type = FEATURE2D_MATCHER_HAMMING;
    _master_options.registration.feature_registration.sparse_feature_extractor_and_matcher.matcher.hamming.max_acceptable_distance = 21;
    _master_options.registration.enable_ecc_registration = true;
    _master_options.registration.ecc.ecch.method = ECC_ALIGN_INVERSE_COMPOSITIONAL_LM;
    _master_options.registration.enable_eccflow_registration = false;
    //_master_options.accumulation.accumulation_method = frame_accumulation_weighted_average;
    _master_options.accumulation.enabled = true;
    _master_options.accumulation.drizzle.drizzleMethod = DRIZZLE_RGB;
    _master_options.accumulation.drizzle.dropSize = 1.0;
    _master_options.accumulation.drizzle.drizzleScale = DRIZZLE_SCALE_10x;

    _stack_options.registration.motion_type = IMAGE_MOTION_TRANSLATION;
    _stack_options.registration.enable_feature_registration = true;
    _stack_options.registration.feature_registration.sparse_feature_extractor_and_matcher.detector.type = SPARSE_FEATURE_DETECTOR_AKAZE;
    _master_options.registration.feature_registration.sparse_feature_extractor_and_matcher.detector.akaze.descriptor_type = AKAZEDescriptorType::DESCRIPTOR_MLDB_UPRIGHT;
    _stack_options.registration.feature_registration.sparse_feature_extractor_and_matcher.matcher.type = FEATURE2D_MATCHER_HAMMING;
    _stack_options.registration.feature_registration.sparse_feature_extractor_and_matcher.matcher.hamming.max_acceptable_distance = 21;

    _stack_options.registration.enable_ecc_registration = true;
    _stack_options.registration.ecc.ecch.method = ECC_ALIGN_INVERSE_COMPOSITIONAL_LM;

    _stack_options.registration.enable_eccflow_registration = true;
    _stack_options.registration.eccflow.downscale_method = ECCFlowDownscalePyramid;
    _stack_options.registration.eccflow.support_scale = 4;
    _stack_options.registration.eccflow.max_pyramid_level = 3;
    _stack_options.registration.eccflow.min_image_size = -1;
    //_stack_options.accumulation.accumulation_method = frame_accumulation_weighted_average;
    _stack_options.accumulation.enabled = true;
    _stack_options.accumulation.drizzle.drizzleMethod = DRIZZLE_RGB;
    _stack_options.accumulation.drizzle.dropSize = 1.0;
    _stack_options.accumulation.drizzle.drizzleScale = DRIZZLE_SCALE_10x;

    //_upscale_options.upscale = frame_upscale_none;
    return true;
  }

  if ( preset_name == "Deep Sky" ) {
    _input_options.filter_bad_pixels = true;
    _input_options.bad_pixels_variation_threshold = 6;

    _master_options.master_selection.master_selection_method = master_frame_specific_index;
    _master_options.master_selection.master_frame_index = 0;
    _master_options.generate_master_frame = false;
    _master_options.unsharp_sigma = 1;
    _master_options.unsharp_alpha = 0.9;
    _master_options.registration.motion_type = IMAGE_MOTION_AFFINE;
    _master_options.registration.enable_feature_registration = true;
    _master_options.registration.feature_registration.sparse_feature_extractor_and_matcher.detector.type = SPARSE_FEATURE_DETECTOR_STAR_EXTRACTOR;
    _master_options.registration.feature_registration.sparse_feature_extractor_and_matcher.descriptor.type = SPARSE_FEATURE_DESCRIPTOR_TRIANGLE;
    _master_options.registration.feature_registration.sparse_feature_extractor_and_matcher.matcher.type = FEATURE2D_MATCHER_TRIANGLES;
    _master_options.registration.enable_ecc_registration = false;
    _master_options.registration.ecc.ecch.method = ECC_ALIGN_INVERSE_COMPOSITIONAL_LM;
    _master_options.registration.enable_eccflow_registration = false;
    //_master_options.accumulation.accumulation_method = frame_accumulation_weighted_average;
    _master_options.accumulation.enabled = true;
    _master_options.accumulation.drizzle.drizzleMethod = DRIZZLE_RGB;
    _master_options.accumulation.drizzle.dropSize = 1.0;
    _master_options.accumulation.drizzle.drizzleScale = DRIZZLE_SCALE_10x;

    _stack_options.registration.motion_type = IMAGE_MOTION_AFFINE;
    _stack_options.registration.enable_feature_registration = true;
    _stack_options.registration.feature_registration.sparse_feature_extractor_and_matcher.detector.type = SPARSE_FEATURE_DETECTOR_STAR_EXTRACTOR;
    _stack_options.registration.feature_registration.sparse_feature_extractor_and_matcher.descriptor.type = SPARSE_FEATURE_DESCRIPTOR_TRIANGLE;
    _stack_options.registration.feature_registration.sparse_feature_extractor_and_matcher.matcher.type = FEATURE2D_MATCHER_TRIANGLES;
    _stack_options.registration.enable_ecc_registration = false;
    _stack_options.registration.ecc.ecch.method = ECC_ALIGN_INVERSE_COMPOSITIONAL_LM;
    _stack_options.registration.enable_eccflow_registration = false;
    //_stack_options.accumulation.accumulation_method = frame_accumulation_weighted_average;
    _stack_options.accumulation.enabled = true;
    _stack_options.accumulation.drizzle.drizzleMethod = DRIZZLE_RGB;
    _stack_options.accumulation.drizzle.dropSize = 1.0;
    _stack_options.accumulation.drizzle.drizzleScale = DRIZZLE_SCALE_10x;
  }

  return false;
}

std::string c_image_stacking_pipeline::output_file_name() const
{
  return _output_file_name;
}

c_frame_registration::sptr c_image_stacking_pipeline::create_frame_registration(const c_image_registration_options & options) const
{
  c_frame_registration::sptr frame_registration =
      c_frame_registration::sptr(new c_frame_registration(options));

  frame_registration->set_feature_image_preprocessor(create_image_preprocessor(
      _image_processing_options.feature_image_processor));

  frame_registration->set_ecc_image_preprocessor(create_image_preprocessor(
      _image_processing_options.ecc_image_processor));

  return frame_registration;
}

bool c_image_stacking_pipeline::setup_frame_accumulation(const c_image_stacking_frame_accumulation_options & opts)
{
  if ( !_drizzle.setup(opts.drizzle) ) {
    CF_ERROR("_drizzle.setup() fails");
    return false;
  }
  return true;
}

std::string c_image_stacking_pipeline::generate_output_file_name() const
{
  std::string output_file_name =
      _output_options.output_file_name;

  if( output_file_name.empty() ) {

    output_file_name =
        ssprintf("%s/%s%s.32F.tiff",
            _output_path.c_str(),
            csequence_name(),
            _output_file_name_postfix.c_str());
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
      name = ssprintf("%s%s", csequence_name(),
          _output_file_name_postfix.c_str());
    }

    if( suffix.empty() || suffix.back() == '.' ) {
      suffix = ".tiff";
    }

    output_file_name =
        ssprintf("%s/%s%s",
            path.c_str(),
            name.c_str(),
            suffix.c_str());
  }


  return output_file_name;
}

void c_image_stacking_pipeline::set_pipeline_stage(int newstage)
{
  const auto oldstage = _pipeline_stage;
  if( newstage != oldstage ) {
    _pipeline_stage = newstage;
    on_status_update();
  }
}

int c_image_stacking_pipeline::pipeline_stage() const
{
  return _pipeline_stage;
}

bool c_image_stacking_pipeline::initialize_pipeline()
{
  set_pipeline_stage(stacking_stage_initialize);

  if (true ) {

    lock_guard lock(mutex());

    _output_file_name_postfix.clear();
    _output_file_name.clear();
    _frame_registration.reset();
    _drizzle.release();
//    _frame_accumulation.reset();
//    _flow_accumulation.reset();
    _generating_master_frame = false;
    _master_options.registration.feature_registration.estimate_options.epipolar_derotation.camera_intrinsics = _camera_intrinsics;
    _stack_options.registration.feature_registration.estimate_options.epipolar_derotation.camera_intrinsics = _camera_intrinsics;
  }

  if ( !base::initialize_pipeline(_input_options) ) {
    CF_ERROR("c_image_stacking_pipeline: base::initialize() fails" );
    return false;
  }

  _output_path = create_output_path(_output_options.output_directory);

  CF_DEBUG("Output path='%s'", this->_output_path.c_str());

  if( _master_options.accumulation.enabled && _master_options.registration.enable_eccflow_registration ) {
    if( _master_options.accumulation.drizzle.canvasMode == CANVAS_MODE_TRACKING ) {
      CF_ERROR("Not supported combination of master registration and accumulation options:\n"
          "eccflow is not supported with CANVAS_MODE_TRACKING");
      return false;
    }
  }

  if( _stack_options.accumulation.enabled && _stack_options.registration.enable_eccflow_registration ) {
    if( _stack_options.accumulation.drizzle.canvasMode == CANVAS_MODE_TRACKING ) {
      CF_ERROR("Not supported combination of stack registration and accumulation options:\n"
          "eccflow is not supported with CANVAS_MODE_TRACKING");
      return false;
    }
  }

  return true;
}


void c_image_stacking_pipeline::cleanup_pipeline()
{
  set_pipeline_stage(stacking_stage_finishing);
  base::cleanup_pipeline();

  //_roi_selection.reset();

  _streak_checker.clear();
  _frame_registration.reset();
  _drizzle.release();

  //_flow_accumulation.reset();
//  if ( _frame_accumulation ) {
//    _frame_accumulation->clear();
//    _frame_accumulation.reset();
//  }


  set_pipeline_stage(stacking_stage_idle);
}


bool c_image_stacking_pipeline::run_pipeline()
{
  bool fOk = false;

  CF_ERROR("FIXME: Not saving pipeline config !");
  //  save(ssprintf("%s/%s.cfg",
  //      output_path_.c_str(),
  //      cname()));

  if( !(fOk = run_image_stacking()) ) {
    CF_ERROR("run_image_stacking() fails");
  }

  return fOk;
}

bool c_image_stacking_pipeline::run_image_stacking()
{
  std::string output_file_name;
  cv::Mat2f upscaled_remap;
  cv::Mat tmp;
  bool fOk;


  CF_DEBUG("Starting '%s: %s' ...",
      csequence_name(), cname());


  /////////////////////////////////////////////////////////////////////////////

  if( _stack_options.enable_registration || _master_options.generate_master_frame ) {

    // SETUP FRAME REGISTRATION
    cv::Mat reference_frame, reference_mask;
    double reference_timestamp = 0;

    // For CANVAS_MODE_TRACKING the very first camera frame will set as initial reference
    if( _stack_options.accumulation.drizzle.canvasMode != CANVAS_MODE_TRACKING ) {
      if( !create_reference_frame(reference_frame, reference_mask, &reference_timestamp) ) {
        CF_ERROR("create_reference_frame() fails");
        return false;
      }
    }

    if( !_stack_options.enable_registration
        || (_master_options.generate_master_frame && _master_options.stop_after_master_frame_generation) ) {
      _frame_registration.reset();
    }
    else {
      if( !(_frame_registration = create_frame_registration(_stack_options.registration)) ) {
        CF_FATAL("create_frame_registration() fails");
        return false;
      }

      if ( !reference_frame.empty() ) {

        if( reference_mask.empty() || reference_mask.type() == CV_8UC1 ) {
        }
        else if( reference_mask.channels() == 1 ) {
          cv::compare(reference_mask, 0, reference_mask, cv::CMP_GT);
        }
        else {
          reduce_color_channels(reference_mask, cv::REDUCE_MIN);
          cv::compare(reference_mask, 0, reference_mask, cv::CMP_GT);
        }

        if( !setup_stack_registration(_frame_registration, reference_frame, reference_mask) ) {
          CF_ERROR("setup_frame_registration() fails");
          return false;
        }

        _frame_registration->set_reference_timestamp(reference_timestamp, true);
      }
    }
  }

  _generating_master_frame = false;

  if ( !_master_options.generate_master_frame || !_master_options.stop_after_master_frame_generation ) {

    c_scope_guard auto_close_video_writers([this]() {
      close_all_writers();
    });

    if( _stack_options.accumulation.enabled ) {
      // lock_guard lock(mutex());
      if( !setup_frame_accumulation(_stack_options.accumulation) ) {
        CF_ERROR("ERROR: setup_frame_accumulation(_stack_options) fails");
        return false;
      }
    }

    //////////////////

    set_pipeline_stage(stacking_stage_in_progress);

    if ( !_input_sequence->open() ) {
      set_status_msg("ERROR: input_sequence->open() fails");
      return false;
    }

    CF_DEBUG("input_sequence->size()=%d", _input_sequence->size());
    set_status_msg("RUNNING ...");

    const int start_pos =
        std::max(_input_options.start_frame_index, 0);

    const int end_pos = _input_options.max_input_frames < 1 ? _input_sequence->size() :
        std::min(_input_sequence->size(), _input_options.start_frame_index + _input_options.max_input_frames);


    if ( !(fOk = process_input_sequence(_input_sequence, start_pos, end_pos)) ) {
      CF_ERROR("process_input_sequence() fails");
      return false;
    }

    set_pipeline_stage(stacking_stage_finishing);
    set_status_msg("FINISHING ...");

    // Flush accumulators
    if ( _stack_options.accumulation.enabled ) {

      cv::Mat avg, acc, accw;
      cv::Mat1b msk;

      if ( true ) {
        // lock_guard lock(mutex());

        if( !_drizzle.compute(avg, msk) ) {
          CF_ERROR("ERROR: frame_accumulation->compute() fails");
        }
        else {
          if( _output_options.save_acc ) {
            if( (acc = _drizzle.accumulator()).empty() ) {
              CF_ERROR("frame_accumulation->get_accumulator() returned empty acc image");
            }
          }
          if( _output_options.save_accw || _output_options.save_substacks ) {
            if( (accw = _drizzle.counter()).empty() ) {
              CF_ERROR("frame_accumulation->get_acc_counters() returned empty accw image");
            }
          }
        }
      }

      if ( avg.empty() ) {
        CF_ERROR("NOT SAVING Empty final avg after _frame_accumulation->compute()");
      }
      else {

        if (  _output_options.save_substacks && _substack_writer.is_open() ) {
          if ( !flush_substack_frame(avg, accw) ) {
            CF_ERROR("ERROR: flush_substack_frame() fails");
          }
        }

        output_file_name = generate_output_file_name();
        CF_DEBUG("Saving '%s'", output_file_name.c_str());
        if ( !write_image(_output_file_name = output_file_name, _output_options, avg, msk) ) {
          CF_ERROR("write_image('%s') fails", output_file_name.c_str());
        }

        if( _output_options.save_acc && !acc.empty() ) {

          set_file_suffix(output_file_name, "-acc.tiff");
          CF_DEBUG("Saving '%s' : %dx%d channel=%d epth=%d", output_file_name.c_str(), acc.cols, acc.rows, acc.channels(), accw.depth());
          if( !save_image(acc, cv::noArray(), output_file_name) ) {
            CF_ERROR("save_image('%s') fails", output_file_name.c_str());
          }
        }

        if( _output_options.save_accw && !accw.empty() ) {
          set_file_suffix(output_file_name, "-accw.tiff");
          CF_DEBUG("Saving '%s' : %dx%d channel=%d epth=%d", output_file_name.c_str(), accw.cols, accw.rows, accw.channels(), accw.depth());
          if( !save_image(accw, cv::noArray(), output_file_name) ) {
            CF_ERROR("save_image('%s') fails", output_file_name.c_str());
          }
        }

        if ( _image_processing_options.accumulated_image_processor ) {
          if ( !_image_processing_options.accumulated_image_processor->process(avg, msk) ) {
            CF_ERROR("post-processor '%s' fails", _image_processing_options.accumulated_image_processor->cname());
          }
          else {

            output_file_name =
                ssprintf("%s/%s%s.32F.PP.tiff",
                    _output_path.c_str(),
                    csequence_name(),
                    _output_file_name_postfix.c_str());

            CF_DEBUG("Saving '%s'", output_file_name.c_str());
            if ( !write_image(_output_file_name = output_file_name, _output_options, avg, msk) ) {
              CF_ERROR("write_image('%s') fails", output_file_name.c_str());
            }
          }
        }
      }
    }

    //////////////////
  }

  set_status_msg("FINISHED");

  return true;
}



bool c_image_stacking_pipeline::setup_stack_registration(const c_frame_registration::sptr & frame_registration,
    cv::Mat & reference_frame, cv::Mat & reference_mask)
{
  INSTRUMENT_REGION("");

  const c_image_registration_options & registration_options =
      frame_registration->options();

  if ( !_frame_registration->setup_reference_frame(reference_frame, reference_mask) ) {
    CF_ERROR("ERROR: frame_registration_->setup_reference_frame() fails");
    return false;
  }

//  if( registration_options.accumulate_and_compensate_turbulent_flow ) {
//    if( registration_options.motion_type > IMAGE_MOTION_EUCLIDEAN ||
//        registration_options.enable_eccflow_registration ) {
//      _flow_accumulation.reset(new c_weigthed_average());
//    }
//  }

  return true;
}

bool c_image_stacking_pipeline::create_reference_frame(cv::Mat & reference_frame, cv::Mat & reference_mask, double * reference_timestamp)
{
  set_status_msg("SELECT REFERENCE FRAME ...");
  COLORID current_colorid = COLORID_UNKNOWN;

  ////////////////////////////////////////////////////////////////////////////////////////////
  if ( _input_sequence->is_live() ) {

    // Select first available frame as master
    if( !read_input_frame(_input_sequence, _input_options, reference_frame, reference_mask, current_colorid, false, true) ) {
      CF_ERROR("read_input_frame() fails");
      return false;
    }

    _input_bpp = _input_sequence->bpp();

    if ( reference_timestamp ) {
      * reference_timestamp = _input_sequence->last_ts();
    }

    if( !select_image_roi(_roi_selection_options, reference_frame, reference_mask, reference_frame, reference_mask) ) {
      CF_FATAL("select_image_roi(reference_frame) fails");
      return false;
    }

    return true;
  }
  ////////////////////////////////////////////////////////////////////////////////////////////

  const c_image_stacking_master_options & master_options = _master_options;
  const std::string & master_filename = master_options.master_selection.master_fiename;

  c_input_sequence::sptr master_sequence;
  int master_source_index = -1;
  int master_frame_global_index = -1;

  set_pipeline_stage(stacking_stage_select_master_frame_index);

  master_sequence =
      select_master_frame2(_input_sequence,
          _input_options,
          master_options.master_selection,
          &master_source_index,
          &master_frame_global_index);

  if ( !master_sequence ) {
    CF_ERROR("select_master_frame2() fails");
    return false;
  }

  if( !master_sequence->is_open() && !master_sequence->open() ) {
    CF_ERROR("master_sequence->open(master_filename='%s) fails", master_filename.c_str());
    return false;
  }


  if( master_frame_global_index < 0 || master_frame_global_index >= master_sequence->size() ) {
    CF_ERROR("BAD master_frame_global_index=%d. master_sequence->size()=%zu",
        master_frame_global_index, master_sequence->size());
    return false;
  }

  _generating_master_frame = true;

  const bool is_external_master_file = master_sequence != _input_sequence;
  int max_frames_to_stack = 0;

  set_pipeline_stage(stacking_stage_generate_reference_frame);

  set_status_msg("CREATE REFERENCE FRAME...");

  if ( master_options.generate_master_frame ) {
    max_frames_to_stack =
        master_options.max_frames_to_generate_master_frame;
  }

  CF_DEBUG("master_frame_global_index=%d max_frames_to_stack=%d is_external_master_file=%d",
      max_frames_to_stack, master_frame_global_index, is_external_master_file);

  ////////////////////////////////////////////////////////////////////////////////////////////
  const int master_frame_pos = master_frame_global_index;

  if( !master_sequence->seek(master_frame_pos) ) {
    CF_ERROR("ERROR: master_sequence->seek(master_frame_pos=%d) fails", master_frame_pos);
    return false;
  }

  if( canceled() ) {
    return false;
  }

  const bool need_raw_bayer_image = _master_options.accumulation.enabled &&
      _master_options.accumulation.drizzle.drizzleMethod == DRIZZLE_CFA;

  if( !read_input_frame(master_sequence, _input_options, reference_frame, reference_mask, current_colorid, is_external_master_file, need_raw_bayer_image) ) {
    CF_FATAL("read_input_frame(reference_frame) fails for master_frame_pos=%d",
        master_frame_pos);
    return false;
  }

  _input_bpp = master_sequence->bpp();
  *reference_timestamp = master_sequence->last_ts();

  if( canceled() ) {
    return false;
  }

  if( reference_frame.empty() ) {
    CF_ERROR("read_input_frame(reference_frame) returns empty frame for master_frame_pos=%d",
        master_frame_pos);
    return false;
  }

  if( !select_image_roi(_roi_selection_options, reference_frame, reference_mask, reference_frame, reference_mask) ) {
    CF_FATAL("select_image_roi(reference_frame) fails");
    return false;
  }

  if( canceled() ) {
    return false;
  }

  if( master_options.apply_input_image_processor && _input_options.input_image_processor ) {
    if( !_input_options.input_image_processor->process(reference_frame, reference_mask) ) {
      CF_ERROR("input_image_processor->process(reference_frame) fails");
      return false;
    }
  }

  if( canceled() ) {
    return false;
  }

  if( reference_frame.channels() > 1 && _input_options.gray_channel != color_channel_dont_change ) {

    if( !extract_channel(reference_frame, reference_frame, cv::noArray(), cv::noArray(), _input_options.gray_channel) ) {
      CF_ERROR("extract_channel(master_channel=%d) fails", _input_options.gray_channel);
      return false;
    }

    if( canceled() ) {
      set_status_msg("canceled");
      return false;
    }
  }

  if( max_frames_to_stack < 2 || master_sequence->size() < 2 ) {
    // Use single frame as reference
  }
  else {
    // Generate from sequence

    if( !(_frame_registration = create_frame_registration(master_options.registration)) ) {
      CF_FATAL("create_frame_registration(master_registration_options) fails");
      return false;
    }

    if( !_frame_registration->setup_reference_frame(reference_frame, reference_mask) ) {
      CF_FATAL("frame_registration_->setup_referece_frame() fails");
      return false;
    }

    if( true ) {
      lock_guard lock(mutex());
      if( !(setup_frame_accumulation(_master_options.accumulation)) ) {
        CF_ERROR("create_frame_accumulation(master_accumulation_options_) fails");
        return false;
      }
    }

    if( canceled() ) {
      return false;
    }

    const int start_frame_index = std::max(0, _input_options.start_frame_index);
    int startpos, endpos;

    if( start_frame_index + max_frames_to_stack >= master_sequence->size() ) {
      startpos = start_frame_index;
      endpos = master_sequence->size();
    }
    else {
      startpos = std::max(start_frame_index, master_frame_pos - max_frames_to_stack / 2);

      if( (endpos = startpos + max_frames_to_stack) >= master_sequence->size() ) {
        startpos = std::max(start_frame_index, master_sequence->size() - max_frames_to_stack);
        endpos = master_sequence->size();
      }
    }

    if( max_frames_to_stack > master_sequence->size() ) {
      max_frames_to_stack = master_sequence->size();
    }

    CF_DEBUG("input_options.start_frame_index=%d \n"
        "master_frame_pos=%d \n"
        "max_frames_to_stack=%d \n"
        "master_sequence->size()=%d\n"
        "startpos=%d\n"
        "endpos=%d\n",
        _input_options.start_frame_index,
        master_frame_pos,
        max_frames_to_stack,
        master_sequence->size(),
        startpos,
        endpos);

    if ( true ) {
      c_scope_guard auto_close_video_writers([this]() {
        close_all_writers();
      });
      if( !process_input_sequence(master_sequence, startpos, endpos) ) {
        CF_ERROR("process_input_sequence() fails");
        return false;
      }
    }

    // Reset master index indicator because master frame was generated from a sequence, not just a single frame

    if( canceled() ) {
      return false;
    }

    // Read accumulators back
    if( true ) {
      // lock_guard lock(mutex());

      if( _drizzle.accumulated_frames() < 1 ) {
        CF_ERROR("ERROR: No frames accumulated for reference frame");
        return false;
      }

      if( !_drizzle.compute(reference_frame, reference_mask) ) {
        CF_ERROR("ERROR: frame_accumulation_->compute() fails");
        return false;
      }

      average_pyramid_inpaint(reference_frame, reference_mask,
          reference_frame, reference_mask, 20);
    }

    if( canceled() ) {
      return false;
    }
  }

  if( master_options.generate_master_frame && master_options.save_master_frame ) {
    write_image(ssprintf("%s/%s-master.tiff", _output_path.c_str(), csequence_name()),
        _output_options,
        reference_frame,
        reference_mask);
  }

  if( true ) {
    lock_guard lock(mutex());

    _frame_registration.reset();
    _drizzle.release();

    if( master_options.unsharp_sigma > 0 && master_options.unsharp_alpha > 0 ) {

      unsharp_mask(reference_frame, reference_frame,
          master_options.unsharp_sigma,
          master_options.unsharp_alpha);
    }
  }

  ////////////////////////////////////////////////////////////////////////////////////////////

  _generating_master_frame = false;

  CF_DEBUG("Reference frame: %dx%d depth=%d channels=%d mask: %dx%d depth=%d channels=%d",
      reference_frame.cols, reference_frame.rows,
      reference_frame.depth(),
      reference_frame.channels(),
      reference_mask.cols, reference_mask.rows,
      reference_mask.depth(),
      reference_mask.channels());

  return true;
}


//bool c_image_stacking_pipeline::create_reference_frame(const c_input_sequence::sptr & input_sequence, bool is_external_master_file,
//    int master_frame_pos, int max_frames_to_stack,
//    cv::Mat & reference_frame,
//    cv::Mat & reference_mask,
//    double * output_reference_timestamp)
//{
//  INSTRUMENT_REGION("");
//
//  const c_image_stacking_master_options & master_options = _master_options;
//  COLORID current_colorid = COLORID_UNKNOWN;
//
//  if( !input_sequence->seek(master_frame_pos) ) {
//    CF_ERROR("ERROR: input_sequence->seek(master_frame_pos=%d) fails", master_frame_pos);
//    return false;
//  }
//
//  if( canceled() ) {
//    return false;
//  }
//
//  const bool need_raw_bayer_image = _master_options.accumulation.enabled &&
//      _master_options.accumulation.drizzle.drizzleMethod == DRIZZLE_CFA;
//
//  if( !read_input_frame(input_sequence, _input_options, reference_frame, reference_mask, current_colorid, is_external_master_file, need_raw_bayer_image) ) {
//    CF_FATAL("read_input_frame(reference_frame) fails for master_frame_pos=%d",
//        master_frame_pos);
//    return false;
//  }
//
//  _input_bpp = input_sequence->bpp();
//  * output_reference_timestamp = input_sequence->last_ts();
//
//  if( canceled() ) {
//    return false;
//  }
//
//  if( reference_frame.empty() ) {
//    CF_ERROR("read_input_frame(reference_frame) returns empty frame for master_frame_pos=%d",
//        master_frame_pos);
//    return false;
//  }
//
//
//  if( !select_image_roi(_roi_selection_options, reference_frame, reference_mask, reference_frame, reference_mask) ) {
//    CF_FATAL("select_image_roi(reference_frame) fails");
//    return false;
//  }
//
//  if( canceled() ) {
//    return false;
//  }
//
//  if( master_options.apply_input_image_processor && _input_options.input_image_processor ) {
//    if( !_input_options.input_image_processor->process(reference_frame, reference_mask) ) {
//      CF_ERROR("input_image_processor->process(reference_frame) fails");
//      return false;
//    }
//  }
//
//  if( canceled() ) {
//    return false;
//  }
//
//  if( reference_frame.channels() > 1 && _input_options.gray_channel != color_channel_dont_change ) {
//
//    if( !extract_channel(reference_frame, reference_frame, cv::noArray(), cv::noArray(), _input_options.gray_channel) ) {
//      CF_ERROR("extract_channel(master_channel=%d) fails", _input_options.gray_channel);
//      return false;
//    }
//
//    if( canceled() ) {
//      set_status_msg("canceled");
//      return false;
//    }
//  }
//
//  if( max_frames_to_stack < 2 || input_sequence->size() < 2 ) {
//    // Use single frame as reference
//  }
//  else {
//    // Generate from sequence
//
//    if( !(_frame_registration = create_frame_registration(master_options.registration)) ) {
//      CF_FATAL("create_frame_registration(master_registration_options) fails");
//      return false;
//    }
//
//    if( !_frame_registration->setup_reference_frame(reference_frame, reference_mask) ) {
//      CF_FATAL("frame_registration_->setup_referece_frame() fails");
//      return false;
//    }
//
//    if( true ) {
//      lock_guard lock(mutex());
//      if( !(setup_frame_accumulation(_master_options.accumulation)) ) {
//        CF_ERROR("create_frame_accumulation(master_accumulation_options_) fails");
//        return false;
//      }
//    }
//
//    if( canceled() ) {
//      return false;
//    }
//
//    const int start_frame_index = std::max(0, _input_options.start_frame_index);
//    int startpos, endpos;
//
//    if( start_frame_index + max_frames_to_stack >= input_sequence->size() ) {
//      startpos = start_frame_index;
//      endpos = input_sequence->size();
//    }
//    else {
//      startpos = std::max(start_frame_index, master_frame_pos - max_frames_to_stack / 2);
//
//      if( (endpos = startpos + max_frames_to_stack) >= input_sequence->size() ) {
//        startpos = std::max(start_frame_index, input_sequence->size() - max_frames_to_stack);
//        endpos = input_sequence->size();
//      }
//    }
//
//    if( max_frames_to_stack > input_sequence->size() ) {
//      max_frames_to_stack = input_sequence->size();
//    }
//
//    CF_DEBUG("input_options.start_frame_index=%d \n"
//        "master_frame_pos=%d \n"
//        "max_frames_to_stack=%d \n"
//        "input_sequence->size()=%d\n"
//        "startpos=%d\n"
//        "endpos=%d\n",
//        _input_options.start_frame_index,
//        master_frame_pos,
//        max_frames_to_stack,
//        input_sequence->size(),
//        startpos,
//        endpos);
//
//    if ( true ) {
//      c_scope_guard auto_close_video_writers([this]() {
//        close_all_writers();
//      });
//      CF_DEBUG("C process_input_sequence");
//      if( !process_input_sequence(input_sequence, startpos, endpos) ) {
//        CF_ERROR("process_input_sequence() fails");
//        return false;
//      }
//      CF_DEBUG("R process_input_sequence");
//    }
//
//    // Reset master index indicator because master frame was generated from a sequence, not just a single frame
//
//    if( canceled() ) {
//      return false;
//    }
//
//    // Read accumulators back
//    if( true ) {
//      // lock_guard lock(mutex());
//
//      if( _drizzle.accumulated_frames() < 1 ) {
//        CF_ERROR("ERROR: No frames accumulated for reference frame");
//        return false;
//      }
//
//      if( !_drizzle.compute(reference_frame, reference_mask) ) {
//        CF_ERROR("ERROR: frame_accumulation_->compute() fails");
//        return false;
//      }
//
//      average_pyramid_inpaint(reference_frame, reference_mask,
//          reference_frame, reference_mask, 20);
//    }
//
//    if( canceled() ) {
//      return false;
//    }
//  }
//
//  if( master_options.generate_master_frame && master_options.save_master_frame ) {
//    write_image(ssprintf("%s/%s-master.tiff", _output_path.c_str(), csequence_name()),
//        _output_options,
//        reference_frame,
//        reference_mask);
//  }
//
//  if( true ) {
//    lock_guard lock(mutex());
//
//    _frame_registration.reset();
//    _drizzle.release();
//
//    if( master_options.unsharp_sigma > 0 && master_options.unsharp_alpha > 0 ) {
//
//      unsharp_mask(reference_frame, reference_frame,
//          master_options.unsharp_sigma,
//          master_options.unsharp_alpha);
//    }
//
//  }
//
//  return true;
//}


bool c_image_stacking_pipeline::accumulate_frame(cv::InputArray current_frame, cv::InputArray current_weights,
    cv::InputArray current_remap, COLORID current_colorid, const cv::Point & tl)
{
  const COLORID colorid =
      _drizzle.method() == DRIZZLE_CFA ?
          _raw_bayer_colorid :
          current_colorid;

  _drizzle.set_colorid(colorid);

  if( is_bayer_pattern(colorid) ) {
    if( !_drizzle.add(_raw_bayer_image, current_weights, current_remap, tl) ) {
      CF_ERROR(" _drizzle.add(_raw_bayer_image) fails");
      return false;
    }
  }
  else {
    if( !_drizzle.add(current_frame, current_weights, current_remap, tl) ) {
      CF_ERROR(" _drizzle.add(current_frame) fails");
      return false;
    }
  }

  return true;
}

bool c_image_stacking_pipeline::process_input_sequence(const c_input_sequence::sptr & input_sequence, int startpos, int endpos)
{
  INSTRUMENT_REGION("");

  cv::Mat current_frame, current_grayscale_frame;
  cv::Mat current_mask, current_binary_mask, current_weights;
  COLORID current_colorid = COLORID_UNKNOWN;

  cv::Mat current_reference_frame, current_reference_mask, current_reference_weights;
  cv::Rect current_reference_crop;

#define DUMP_TRANS 0
#if DUMP_TRANS
  c_stdio_file fp;
#endif

  const c_image_registration_options & registration =
      _generating_master_frame ? _master_options.registration :
          _stack_options.registration;

  const c_image_stacking_frame_accumulation_options & accumulation =
      _generating_master_frame ? _master_options.accumulation :
          _stack_options.accumulation;

  const bool is_bayer_accumulate = accumulation.enabled &&
      accumulation.drizzle.drizzleMethod == DRIZZLE_CFA;

  if ( !input_sequence->seek(startpos) ) {
    CF_ERROR("input_sequence->seek(startpos=%d) fails", startpos);
    return false;
  }

  if ( input_sequence->is_live() ) {
    _total_frames = INT_MAX;
  }
  else {
    _total_frames = endpos - startpos;
    if ( _total_frames < 1 ) {
      CF_ERROR("INPUT ERROR: Number of frames to process = %d is less than 1", _total_frames);
      return false;
    }
  }

  const auto grayscale_frame_required = [&]() -> bool {
    return _input_options.enable_streak_checker || _frame_registration != nullptr;
  };

  _processed_frames = 0;
  _accumulated_frames = 0;

  CF_DEBUG("TOTAL_FRAMES=%d", _total_frames);
  int curpos;

  for ( ; _processed_frames < _total_frames; ++_processed_frames, on_frame_processed() ) {

    if ( canceled() ) {
      set_status_msg("canceled");
      break;
    }

    if( is_bad_frame_index(input_sequence->current_pos()) ) {
      CF_DEBUG("[F %d] Skip frame as blacklisted", input_sequence->current_pos());
      input_sequence->seek(input_sequence->current_pos() + 1);
      continue;
    }

    if( canceled() ) {
      set_status_msg("canceled");
      break;
    }

    if ( !read_input_frame(input_sequence, _input_options, current_frame, current_mask, current_colorid, false, is_bayer_accumulate) ) {
      CF_ERROR("[F %d] read_input_frame() fails", input_sequence->current_pos());
      break;
    }

    _input_bpp = input_sequence->bpp();
    curpos = input_sequence->current_pos() - 1;

    if ( canceled() ) {
      set_status_msg("canceled");
      break;
    }

    if ( current_frame.empty() ) {
      continue;
    }

    if ( !select_image_roi(_roi_selection_options, current_frame, current_mask, current_frame, current_mask) ) {
      CF_ERROR("[F %d] select_image_roi() fails", curpos);
      continue;
    }

    if ( canceled() ) {
      set_status_msg("canceled");
      break;
    }

    if( _input_options.input_image_processor ) {
      if( !_generating_master_frame || _master_options.apply_input_image_processor ) {
        if( !_input_options.input_image_processor->process(current_frame, current_mask) ) {
          CF_ERROR("[F %d] input_image_processor->process() fails", curpos);
          continue;
        }
        if ( canceled() ) {
          set_status_msg("canceled");
          break;
        }
      }
    }
    if( _output_options.save_preprocessed_frames ) {
      CF_DEBUG("X: current_colorid=%d (%s)", (int)(current_colorid), toCString(current_colorid));
      if( !save_preprocessed_video(current_frame, current_mask, curpos, current_colorid) ) {
        CF_ERROR("save_preprocessed_video() fails");
        return false;
      }
      if( canceled() ) {
        set_status_msg("canceled");
        break;
      }
    }


    // Convert raw mask to binary / weights
    if ( current_mask.empty() || current_mask.type() == CV_8UC1 ) {
      current_binary_mask = current_mask;
    }
    else if ( current_mask.channels() == 1 ) {
      cv::compare(current_mask, 0, current_binary_mask, cv::CMP_GT);
    }
    else if ( current_mask.channels() == current_frame.channels() ) {
      reduce_color_channels(current_mask, current_binary_mask, cv::REDUCE_MIN);
      cv::compare(current_binary_mask, 0, current_binary_mask, cv::CMP_GT);
    }
    else {
      CF_ERROR("[F %d] Bad input mask: depth=%d channels=%d. Image channels=%d", curpos,
          current_mask.depth(), current_mask.channels(), current_frame.channels());
      continue;
    }

    if( !compute_weights_required(accumulation) ) {
      current_weights = current_mask;
    }
    else if ( current_mask.empty() || current_mask.type() == CV_8UC1 ) {
      compute_weights(accumulation, current_frame, current_binary_mask, current_weights);
    }
    else {
      current_weights = current_mask;
    }

    if ( canceled() ) {
      set_status_msg("canceled");
      break;
    }

    // Convert current frame to grayscale
    if ( current_frame.channels() == 1 || !grayscale_frame_required() ) {
      current_grayscale_frame = current_frame;
    }
    else {
      color_channel_type channel = _input_options.gray_channel;
      if ( channel < 0 || channel == color_channel_dont_change ) {
        channel = color_channel_gray;
      }

      const bool fOk =
          extract_channel(current_frame, current_grayscale_frame,
              cv::noArray(), cv::noArray(),
              channel);

      if( !fOk ) {
        CF_ERROR("extract_channel(gray_channel=%d) fails", channel);
        return false;
      }

      if( canceled() ) {
        set_status_msg("canceled");
        break;
      }
    }

    if( _input_options.enable_streak_checker ) {

      const bool streaksDetected =
          _streak_checker.check_for_streaks(_input_options.streak_checker,
              current_grayscale_frame, current_binary_mask);

      if( streaksDetected ) {
        CF_ERROR("[F %4d] :  Streaks Detected, skip frame");
        continue;
      }

      if( canceled() ) {
        set_status_msg("canceled");
        break;
      }
    }

    /////////////////////////////////////

    if ( _frame_registration ) {

      bool need_registration = true;

      _frame_registration->set_current_timestamp(input_sequence->last_ts(),
          input_sequence->has_last_ts());

      if ( _drizzle.mode() == CANVAS_MODE_TRACKING ) {
        if ( _drizzle.accumulated_frames() < 1 ) {
          need_registration = false;
          current_reference_crop = cv::Rect(0,0,0,0);
        }
        else if ( !_drizzle.getReferenceCrop(current_reference_frame, current_reference_mask, current_reference_crop) ) {
          CF_ERROR("[F %d] getReferenceCrop() fails");
          return false;
        }
        else {
          if( canceled() ) {
            set_status_msg("canceled");
            break;
          }

          CF_DEBUG("[F %d] call  setup_reference_frame(): %dx%d", curpos, current_reference_frame.cols, current_reference_frame.rows);
          if ( !_frame_registration->setup_reference_frame(current_reference_frame, current_reference_mask) ) {
            CF_ERROR("[F %d] setup_reference_frame() fails");
            return false;
          }

          if( canceled() ) {
            set_status_msg("canceled");
            break;
          }
        }
      }

      if ( need_registration ) {
        CF_DEBUG("[F %d] CALL REGISTER", curpos);

        const bool registered =
            _frame_registration->register_frame(current_grayscale_frame,
                current_binary_mask);

        CF_DEBUG("[F %d] REGISTERED=%d", curpos, registered);

        if( canceled() ) {
          set_status_msg("canceled");
          break;
        }

        if ( !save_feature_video(curpos) )  {
          CF_ERROR("save_feature_video() fails");
          return false;
        }

        if( canceled() ) {
          set_status_msg("canceled");
          break;
        }

        if( !save_ecc_video(curpos) ) {
          CF_ERROR("save_ecc_video() fails");
          return false;
        }

        if( canceled() ) {
          set_status_msg("canceled");
          break;
        }

        if ( !save_sparse_matches_video(curpos) )  {
          CF_ERROR("save_sparse_matches_video() fails");
          return false;
        }

        if( canceled() ) {
          set_status_msg("canceled");
          break;
        }

        if( !registered ) {
          CF_ERROR("[F %6d] register_frame() fails", curpos);
          continue;
        }

        if ( !save_sparse_matches_blend_video(curpos) ) {
          CF_ERROR("[F %6d] save_sparse_matches_video() fails\n",
              _processed_frames + startpos);
          return false;
        }

        if( canceled() ) {
          set_status_msg("canceled");
          break;
        }

        if( _output_options.save_aligned_frames ) {

          cv::Mat aligned_frame, aligned_mask;

          _frame_registration->custom_remap(_frame_registration->current_remap(),
              current_frame, aligned_frame, current_mask, aligned_mask,
              ECC_INTER_LANCZOS4,
              ECC_BORDER_REFLECT101);

          if( !save_aligned_video(aligned_frame, aligned_mask, curpos, current_colorid) ) {
            CF_ERROR("save_aligned_video() fails");
            return false;
          }
        }

        /////////////////
  #if DUMP_TRANS
        if ( !fp.is_open() ) {
          if ( !fp.open("/home/projects/temp/TE/TRANSLATIONS.txt", "w") ) {
            CF_ERROR("ERROR: can not write TRANS.txt: %s", strerror(errno));
          }
          else {
            fprintf(fp, "FRAME\tTx\tTy\n");
          }
        }
        if ( fp.is_open() ) {
          const auto T = _frame_registration->image_transform()->translation();
          fprintf(fp, "%6d\t%+12g\t%+12g\n", curpos, T(0), T(1));
        }
  #endif
        /////////////////
      }


      bool reset_reference_frame = false;
      if( !_generating_master_frame && _output_options.save_substacks && _output_options.substack_frames > 0 ) {

        if( _drizzle.accumulated_frames() >= _output_options.substack_frames ) {
          reset_reference_frame = true;
        }
        else if ( _output_options.max_substack_translation > 0 && _frame_registration ) {
          const c_image_transform::sptr & transform = _frame_registration->image_transform();
          if ( transform ) {
            const cv::Vec2f T = transform->translation();
            const double t = std::sqrt(T(0)*T(0) + T(1)*T(1));
            if ( t > _output_options.max_substack_translation ) {
              reset_reference_frame = true;
              CF_ERROR("Big translation t=%g Tx=%g Ty=%g > %g", t, T(0), T(1), _output_options.max_substack_translation);
            }
          }
        }

        if( reset_reference_frame ) {

          cv::Mat avgc, avgw;

          if( !_drizzle.compute(avgc) ) {
            CF_ERROR("_frame_accumulation->compute() fails for substack image");
          }
          else {
            avgw = _drizzle.counter();
          }

          if( !avgc.empty() && !flush_substack_frame(avgc, avgw) ) {
            CF_ERROR("flush_substack_frame() fails");
            return false;
          }

          if( true ) {
            CF_DEBUG("[F %6d] RESET REFERENCE FRAME", curpos);
            lock_guard lock(mutex());
            _drizzle.clear();
            _frame_registration->setup_reference_frame(current_grayscale_frame, current_binary_mask);
          }

          if ( canceled() ) {
            set_status_msg("canceled");
            break;
          }
        }
      }

      /////////////////

      //current_remap = _frame_registration->current_remap();
    }

    /////////////////////////////////////////////////////////////////////////////////

    if( _output_options.save_accm ) {
      if( !save_accumulation_masks_video(current_frame, current_weights, curpos) ) {
        CF_ERROR("save_accumulation_masks_video() fails");
        return false;
      }
      if( canceled() ) {
        set_status_msg("canceled");
        break;
      }
    }

    /////////////////////////////////////////////////////////////////////////////////

    if ( accumulation.enabled || (_frame_registration && _drizzle.mode() == CANVAS_MODE_TRACKING)) {

      cv::Mat2f current_remap;
      cv::Point tl;

      if ( _frame_registration ) {

        if ( _drizzle.mode() != CANVAS_MODE_TRACKING  ) {
          current_remap = _frame_registration->current_remap();
        }
        else if ( !current_reference_crop.empty() ) {

          const c_image_transform::sptr & current_transform =
              _frame_registration->image_transform();

          const cv::Rect rbox = current_reference_crop;
          const cv::Rect newReferenceBBox = computeNewBoundingBox(current_transform, current_frame.size());

          CF_DEBUG("[F %d] rbox: {x=%d y=%d w=%d h=%d}", _input_sequence->current_pos() - 1,
              rbox.x, rbox.y,
              rbox.width, rbox.height);

          const cv::Vec2f oldCr = current_transform->Cr();
          const cv::Vec2f newCr = oldCr - cv::Vec2f(newReferenceBBox.x, newReferenceBBox.y);

          CF_DEBUG("[F %d] newReferenceBBox: {x=%d y=%d w=%d h=%d} Cr: {x=%g y=%g} -> {x=%g y=%g}",
              _input_sequence->current_pos() - 1,
              newReferenceBBox.x, newReferenceBBox.y,
              newReferenceBBox.width, newReferenceBBox.height,
              oldCr(0), oldCr(1),
              newCr(0), newCr(1));

          const cv::Rect newCanvasBox(newReferenceBBox.x + rbox.x, newReferenceBBox.y + rbox.y,
              newReferenceBBox.width, newReferenceBBox.height);

          CF_DEBUG("[F %d] newCanvasBox: {x=%d y=%d w=%d h=%d}", _input_sequence->current_pos() - 1,
              newCanvasBox.x, newCanvasBox.y,
              newCanvasBox.width, newCanvasBox.height);

          current_transform->set_Cr(newCr);
          current_transform->create_remap(newCanvasBox.size(), current_remap);
          tl = newCanvasBox.tl();
        }
      }

      CF_DEBUG("[F %d] call  accumulate_frame(): current_remap: %dx%d tl=%d,%d", curpos, current_remap.cols, current_remap.rows, tl.x, tl.y);
      if ( !accumulate_frame(current_frame, current_weights, current_remap, current_colorid, tl) ) {
        CF_DEBUG("[F %d] accumulate_frame() fails", curpos);
        return false;
      }
      if ( canceled() ) {
        set_status_msg("canceled");
        break;
      }

      if( _output_options.save_incremental_frames ) {
        if ( !save_incremental_video(curpos) ) {
          CF_ERROR("save_incremental_video() fails");
          return false;
        }
        if ( canceled() ) {
          set_status_msg("canceled");
          break;
        }
      }
    }

    /////////////////////////////////////

    ///////////////
    ++_accumulated_frames;
    on_status_update();
  }

  return true;
}

bool c_image_stacking_pipeline::compute_weights_required(const c_image_stacking_frame_accumulation_options & opts) const
{
  return opts.sharpness_measure.kradius > 0;
}

void c_image_stacking_pipeline::compute_weights(const c_image_stacking_frame_accumulation_options & opts,
    const cv::Mat & src, const cv::Mat & srcmask,
    cv::Mat & dst) const
{
  compute_local_variance_map(src, opts.sharpness_measure, dst);
  if( !srcmask.empty() ) {
    dst.setTo(0, ~srcmask);
  }
}

void c_image_stacking_pipeline::compute_relative_weights(const cv::Mat & wc, const cv::Mat & mc, const cv::Mat & wref, cv::Mat & wrel)
{
  INSTRUMENT_REGION("");

  cv::divide(wc, wref, wrel);
  if ( mc.size() == wrel.size() ) {
    wrel.setTo(0, ~mc);
  }

}

//static bool remap2optflow(cv::InputArray src, cv::OutputArray dst)
//{
//  const cv::Mat2f rmap = src.getMat();
//
//  cv::Mat2f flow = createOutOfPlace(src,dst, src.size(), src.type());
//
//  no_parallel_for(0, rmap.rows, [&](const auto & range) {
//    for ( int y = rbegin(range), ny = rend(range); y < ny; ++y ) {
//      const cv::Vec2f * mp = (const cv::Vec2f * )rmap[y];
//      cv::Vec2f * __restrict fp = (cv::Vec2f * )flow[y];
//      for( int x = 0; x < rmap.cols; ++x ) {
//        *fp++ = *mp++ - cv::Vec2f(x, y);
//      }
//    }
//  });
//
//  assignOutOfPlace(dst, flow);
//
//  return true;
//}
//

const c_enum_member * c_image_stacking_pipeline::get_preview_displays() const
{
  static const c_enum_member members[] = {
      { 0, "ACC", "" },
      { 1, "CNTR", "" },
      //{ 2, "RFLOW", "" },
      { 0 },
  };

  return members;
}

bool c_image_stacking_pipeline::get_display_image(cv::OutputArray dst, cv::OutputArray dst_mask)
{
  switch (_pipeline_stage) {
    case stacking_stage_idle:
      break;

    case stacking_stage_initialize:
      break;

    case stacking_stage_select_master_frame_index:
      if( dst.needed() ) {
        _current_master_frame_candidate.copyTo(dst);
      }
      if( dst_mask.needed() ) {
        _current_master_frame_candidate_mask.copyTo(dst_mask);
      }
      return true;

    case stacking_stage_generate_reference_frame:
      case stacking_stage_in_progress:
      case stacking_stage_finishing: {
        if( _drizzle.accumulated_frames() > 0 ) {

          if ( _preview_display <= 0 ) {
            if( !_drizzle.compute(dst, dst_mask, _input_bpp > 1 ? (1 << _input_bpp) : 1) ) {
              CF_ERROR("frame_accumulation_->compute() fails");
              return false;
            }
          }
          else { // if (_preview_display == 1 ) {
            //_drizzle.counter().copyTo(dst);
            dst.assign(_drizzle.counter()); // may be dangerous
            dst_mask.release();
          }
//          else {
//            if ( !_frame_registration )  {
//              dst.release();
//            }
//            else {
//              remap2optflow(_frame_registration->current_remap(), dst);
//            }
//            dst_mask.release();
//          }

          return true;
        }
        break;
      }
  }

  return false;
}



//bool c_image_stacking_pipeline::upscale_required(bool generating_master_frame) const
//{
//  if ( generating_master_frame ) {
//    return false;
//  }
//
//  return _upscale_options.upscale_option != frame_upscale_none ;
//}

bool c_image_stacking_pipeline::write_image(const std::string & output_file_name,
    const c_image_stacking_output_options & output_options,
    const cv::Mat & output_image, const cv::Mat & output_mask)
{
  INSTRUMENT_REGION("");
  CF_DEBUG("image_to_write: %dx%d channels=%d depth=%d output_mask: %dx%d channels=%d depth=%d",
      output_image.cols, output_image.rows, output_image.channels(), output_image.depth(),
      output_mask.cols, output_mask.rows, output_mask.channels(), output_mask.depth());
  return save_image(output_image, output_mask, output_file_name);
}

bool c_image_stacking_pipeline::serialize(c_config_setting settings, bool save)
{
  static const auto get_group =
      [](c_config_setting setting, bool save, const std::string & name) {
        return save ? setting.add_group(name) : setting[name];
      };

  if ( !base::serialize(settings, save) ) {
    CF_ERROR("base::serialize(save=%d) fails", save);
    return false;
  }

  c_config_setting section, subsection, subsubsection;

  SERIALIZE_OPTION(settings, save, *this, _camera_intrinsics);

  if( (section = get_group(settings, save, "input_options")) ) {
    serialize_base_image_stacking_input_options(section, save, _input_options);
    SERIALIZE_OPTION(section, save, _input_options, gray_channel);
    SERIALIZE_OPTION(section, save, _input_options, enable_streak_checker);
    if( auto group = get_group(section, save, "streak_checker") ) {
      serialize_quick_streak_checker_options(group, save, _input_options.streak_checker);
    }
  }

  if( (section = get_group(settings, save, "roi")) ) {
    serialize_base_roi_selection_options(section, save, _roi_selection_options);
  }


//  if( (section = get_group(settings, save, "upscale")) ) {
//    SERIALIZE_OPTION(section, save, _upscale_options, upscale);
//  }

  if( (section = get_group(settings, save, "master_frame_options")) ) {

    c_image_stacking_master_options & opts = _master_options;

    SERIALIZE_OPTION(section, save, opts, apply_input_image_processor);
    SERIALIZE_OPTION(section, save, opts, generate_master_frame);
    SERIALIZE_OPTION(section, save, opts, stop_after_master_frame_generation);
    SERIALIZE_OPTION(section, save, opts, save_master_frame);
    SERIALIZE_OPTION(section, save, opts, max_frames_to_generate_master_frame);
    SERIALIZE_OPTION(section, save, opts, unsharp_sigma);
    SERIALIZE_OPTION(section, save, opts, unsharp_alpha);
    //SERIALIZE_OPTION(section, save, opts, master_channel);

    if( (subsection = get_group(section, save, "master_frame_selection")) ) {
      SERIALIZE_OPTION(subsection, save, opts.master_selection, master_selection_method);
      SERIALIZE_OPTION(subsection, save, opts.master_selection, master_fiename);
      SERIALIZE_OPTION(subsection, save, opts.master_selection, master_frame_index);

      if( auto group = get_group(subsection, save, "quality_estimation") ) {
        SERIALIZE_OPTION(group, save, opts.master_selection, max_frames_to_scan);
        if( auto group2 = get_group(group, save, "c_local_variance_map_options") ) {
          serialize_local_variance_map_options(group2, save, opts.master_selection.quality_estimation);
        }
      }
    }

    if( (subsection = get_group(section, save, "registration")) ) {
      SERIALIZE_OBJECT(subsection, save, opts.registration);
    }
  }

  if( (section = get_group(settings, save, "stacking_options")) ) {

    c_image_stacking_options & opts = _stack_options;

    SERIALIZE_OPTION(section, save, opts, unsharp_sigma);
    SERIALIZE_OPTION(section, save, opts, unsharp_alpha);
    SERIALIZE_OPTION(section, save, opts, enable_registration);

    if( (subsection = get_group(section, save, "registration")) ) {
      SERIALIZE_OBJECT(subsection, save, opts.registration);
    }
  }

  if( (section = get_group(settings, save, "master_accumulation")) ) {

    c_image_stacking_frame_accumulation_options & opts = _master_options.accumulation;
    SERIALIZE_OPTION(section, save, opts, enabled);
    if( auto group = SERIALIZE_GROUP(section, save, "drizzle") ) {
      serialize_canvas_drizzle_options(group, save, opts.drizzle);
    }


//    SERIALIZE_OPTION(section, save, opts, accumulation_method);
//    SERIALIZE_OPTION(section, save, opts, drizzle_scale);
//    SERIALIZE_OPTION(section, save, opts, drizzle_drop_scale);

    if( auto group = SERIALIZE_GROUP(section, save, "sharpness_measure") ) {
      serialize_local_variance_map_options(group, save, opts.sharpness_measure);
    }

//    if( (subsection = get_group(section, save, "c_laplacian_pyramid_focus_stacking")) ) {
//
//      c_laplacian_pyramid_focus_stacking::options &fs = opts.fs;
//
//      SERIALIZE_OPTION(subsection, save, fs, fusing_policy);
//      SERIALIZE_OPTION(subsection, save, fs, inpaint_mask_holes);
//      SERIALIZE_OPTION(subsection, save, fs, avgchannel);
//      SERIALIZE_OPTION(subsection, save, fs, kradius);
//      SERIALIZE_OPTION(subsection, save, fs, inpaint_mask_holes);
//    }
  }

  if( (section = get_group(settings, save, "stack_accumulation")) ) {

    c_image_stacking_frame_accumulation_options & opts = _stack_options.accumulation;
    SERIALIZE_OPTION(section, save, opts, enabled);
    if( auto group = SERIALIZE_GROUP(section, save, "drizzle") ) {
      serialize_canvas_drizzle_options(group, save, opts.drizzle);
    }

//    SERIALIZE_OPTION(section, save, opts, accumulation_method);
//    SERIALIZE_OPTION(section, save, opts, drizzle_scale);
//    SERIALIZE_OPTION(section, save, opts, drizzle_drop_scale);

    if( auto group = SERIALIZE_GROUP(section, save, "sharpness_measure") ) {
      serialize_local_variance_map_options(group, save, opts.sharpness_measure);
    }

//    if( (subsection = get_group(section, save, "c_laplacian_pyramid_focus_stacking")) ) {
//
//      c_laplacian_pyramid_focus_stacking::options &fs = opts.fs;
//      SERIALIZE_OPTION(subsection, save, fs, fusing_policy);
//      SERIALIZE_OPTION(subsection, save, fs, inpaint_mask_holes);
//      SERIALIZE_OPTION(subsection, save, fs, avgchannel);
//      SERIALIZE_OPTION(subsection, save, fs, kradius);
//      SERIALIZE_OPTION(subsection, save, fs, inpaint_mask_holes);
//    }
  }

  // c_image_stacking_output_options output_options_;
  if( (section = get_group(settings, save, "output")) ) {

    SERIALIZE_OPTION(section, save, _output_options, output_directory);
    SERIALIZE_OPTION(section, save, _output_options, output_file_name);

    SERIALIZE_OPTION(section, save, _output_options, save_substacks);
    if( (subsection = SERIALIZE_GROUP(section, save, "substack_output_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, substack_frames);
      // SERIALIZE_OPTION(subsection, save, _output_options, update_substack_reference);
      SERIALIZE_OPTION(subsection, save, _output_options, max_substack_translation);
      SERIALIZE_OPTION(subsection, save, _output_options, substack_output_options);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_preprocessed_frames);
    if( (subsection = get_group(section, save, "output_preprocessed_video_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_preprocessed_video_options);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_aligned_frames);
    SERIALIZE_OPTION(section, save, _output_options, save_aligned_weights);
    SERIALIZE_OPTION(section, save, _output_options, save_aligned_remap);

    if( (subsection = get_group(section, save, "output_aligned_video_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_aligned_video_options);
    }
    if( (subsection = get_group(section, save, "output_aligned_weights_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_aligned_weights_options);
    }
    if( (subsection = get_group(section, save, "output_aligned_remap_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_aligned_remap_options);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_feature_frames);
    if( (subsection = get_group(section, save, "output_feature_video_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_feature_video_options);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_ecc_frames);
    if( (subsection = get_group(section, save, "output_ecc_video_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_ecc_video_options);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_acc);
    if( (subsection = get_group(section, save, "output_acc_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_acc_options);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_accm);
    if( (subsection = get_group(section, save, "output_accm_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_accm_options);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_accw);
    if( (subsection = get_group(section, save, "output_accw_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_accw_options);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_incremental_frames);
    if( (subsection = get_group(section, save, "output_incremental_video_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_incremental_video_options);
    }
    if( (subsection = get_group(section, save, "output_incremental_weigths_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_incremental_weigths_options);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_eccflow_frames);
    if( (subsection = get_group(section, save, "output_eccflow_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_eccflow_options);
      SERIALIZE_OPTION(subsection, save, _output_options.output_eccflow_options, hsv_max_motion);
    }

    SERIALIZE_OPTION(section, save, _output_options, save_sparse_matches_video);
    if( (subsection = get_group(section, save, "output_sparse_matches_video_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_sparse_matches_video_options);
    }


    SERIALIZE_OPTION(section, save, _output_options, save_sparse_match_blend_frames);
    if( (subsection = get_group(section, save, "output_sparse_match_blend_options")) ) {
      SERIALIZE_OPTION(subsection, save, _output_options, output_sparse_match_blend_options);
    }
  }

  if( (section = get_group(settings, save, "image_processing")) ) {
    if( save ) {

      save_settings(settings, "feature_image_processor",
          _image_processing_options.feature_image_processor ?
              _image_processing_options.feature_image_processor->name() : "");

      save_settings(settings, "ecc_image_processor",
          _image_processing_options.ecc_image_processor ?
              _image_processing_options.ecc_image_processor->name() : "");

      save_settings(settings, "aligned_image_processor",
          _image_processing_options.aligned_image_processor ?
              _image_processing_options.aligned_image_processor->name() : "");

//      save_settings(settings, "incremental_frame_processor",
//          _image_processing_options.incremental_frame_processor ?
//              _image_processing_options.incremental_frame_processor->name() : "");

      save_settings(settings, "accumulated_image_processor",
          _image_processing_options.accumulated_image_processor ?
              _image_processing_options.accumulated_image_processor->name() : "");
    }
    else {

      std::string s;

      if( load_settings(settings, "feature_image_processor", &s) && !s.empty() ) {
        _image_processing_options.feature_image_processor =
            c_image_processor_collection::default_instance()->get(s);
      }
      if( load_settings(settings, "ecc_image_processor", &s) && !s.empty() ) {
        _image_processing_options.ecc_image_processor =
            c_image_processor_collection::default_instance()->get(s);
      }
      if( load_settings(settings, "aligned_image_processor", &s) && !s.empty() ) {
        _image_processing_options.aligned_image_processor =
            c_image_processor_collection::default_instance()->get(s);
      }
//      if( load_settings(settings, "incremental_frame_processor", &s) && !s.empty() ) {
//        _image_processing_options.incremental_frame_processor =
//            c_image_processor_collection::default_instance()->get(s);
//      }
      if( load_settings(settings, "accumulated_image_processor", &s) && !s.empty() ) {
        _image_processing_options.accumulated_image_processor =
            c_image_processor_collection::default_instance()->get(s);
      }
    }
  }

  return true;
}

bool c_image_stacking_pipeline::has_master_frame() const
{
  return true;
}

void c_image_stacking_pipeline::set_master_source(const std::string & master_source_path)
{
  _master_options.master_selection.master_fiename = master_source_path;
}

std::string c_image_stacking_pipeline::master_source() const
{
  return _master_options.master_selection.master_fiename;
}

void c_image_stacking_pipeline::set_master_frame_index(int v)
{
  _master_options.master_selection.master_selection_method = master_frame_specific_index;
  _master_options.master_selection.master_frame_index = v;
}

int c_image_stacking_pipeline::master_frame_index() const
{
  return _master_options.master_selection.master_frame_index;
}

bool c_image_stacking_pipeline::copy_parameters(const c_image_processing_pipeline::sptr & dst) const
{
  if ( !base::copy_parameters(dst) ) {
    CF_ERROR("c_image_stacking_pipeline::base::copyParameters() fails");
    return false;
  }

  this_class::sptr p =
      std::dynamic_pointer_cast<this_class>(dst);

  if( !p ) {
    CF_ERROR("std::dynamic_pointer_cast<this_class=%s>(dst) fails",
        get_class_name().c_str());
    return false;
  }

  const std::string backup_master_source_fiename =
      p->_master_options.master_selection.master_fiename;

  const int backup_master_frame_index =
      p->_master_options.master_selection.master_frame_index;


  p->_input_options = this->_input_options;
  p->_roi_selection_options = this->_roi_selection_options;
  //p->_upscale_options = this->_upscale_options;
  p->_master_options = this->_master_options;
  p->_stack_options = this->_stack_options ;
  p->_output_options = this->_output_options;
  p->_image_processing_options = this->_image_processing_options;
  p->_camera_intrinsics = this->_camera_intrinsics;

  p->_master_options.master_selection.master_fiename =
      backup_master_source_fiename;

  p->_master_options.master_selection.master_frame_index =
      backup_master_frame_index;

  return true;
}


bool c_image_stacking_pipeline::save_preprocessed_video(const cv::Mat & current_frame, const cv::Mat & current_mask,
    int seqindex, enum COLORID colorid)
{
  if ( !_output_options.save_preprocessed_frames ) {
    return true;
  }

  c_output_frame_writer & writer =
      _preprocessed_video_writer;

  const c_output_frame_writer_options & output_opts =
      _output_options.output_preprocessed_video_options;

  const bool fOK =
      add_output_writer(writer, output_opts,
          ssprintf(".preproc%s",_generating_master_frame ? "-master" : ""),
          ".ser");

  if( !fOK ) {
    CF_ERROR("Can not open output writer '%s'",
        writer.filename().c_str());
    return false;
  }

  return writer.write(current_frame, current_mask, seqindex, colorid);
}


bool c_image_stacking_pipeline::save_sparse_matches_blend_video(int seqindex)
{
  if ( !_output_options.save_sparse_match_blend_frames || !_frame_registration ) {
    return true;
  }

  const c_sparse_feature_extractor_and_matcher::sptr & feature_matcher =
      _frame_registration->sparse_feature_extractor_and_matcher();

  if( !feature_matcher ) {
    return true;
  }

  const cv::Mat & referece_image =
      _frame_registration->reference_feature_image();

  const cv::Mat & current_image =
      _frame_registration->current_feature_image();

  if ( !referece_image.empty() && current_image.size() == referece_image.size() ) {

    const std::vector<cv::Point2f> & matched_reference_positions =
        feature_matcher->matched_reference_positions();

    const std::vector<cv::Point2f> & matched_current_positions =
        feature_matcher->matched_current_positions();


    c_output_frame_writer & writer =
        _sparse_match_blend_writer;

    const c_output_frame_writer_options & output_opts =
        _output_options.output_sparse_match_blend_options;

    const bool fOK =
        add_output_writer(writer, output_opts,
            ssprintf(".sparse-matches%s",_generating_master_frame ? "-master" : ""),
            ".avi");

    if( !fOK ) {
      CF_ERROR("Can not open output writer '%s'",
          writer.filename().c_str());
      return false;
    }


    cv::Mat display;
    cv::addWeighted(referece_image, 0.5, current_image, 0.5, 0, display);

    if ( display.channels() == 1 ) {
      cv::cvtColor(display, display, cv::COLOR_GRAY2BGR);
    }

    const size_t n = matched_reference_positions.size();
    for( size_t i = 0; i < n; ++i ) {

      const cv::Point2f & rp =
          matched_reference_positions[i];

      const cv::Point2f & cp =
          matched_current_positions[i];

      cv::line(display, rp, cp, CV_RGB(32, 255, 32), 1,
          cv::LINE_AA);

    }

    if( !writer.write(display, cv::noArray(), seqindex) ) {
      CF_ERROR("writer.write() fails: %s",
          writer.filename().c_str());
      return false;
    }

  }

  return true;
}

bool c_image_stacking_pipeline::save_feature_video(int seqindex)
{
  if( !_output_options.save_feature_frames || !_frame_registration ) {
    return true;
  }

  const cv::Mat & current_frame = _frame_registration->current_feature_image();
  const cv::Mat & current_mask = _frame_registration->current_feature_mask();
  const c_output_frame_writer_options & output_opts = _output_options.output_feature_video_options;
  c_output_frame_writer & writer = _feaure_writer;

  if( current_frame.empty() ) {
    return true;
  }

  const bool fOK =
      add_output_writer(writer, output_opts,
          ssprintf(".feat%s", _generating_master_frame ? "-master" : ""),
          ".ser");

  if( !fOK ) {
    CF_ERROR("Can not open output writer '%s'", writer.filename().c_str());
    return false;
  }

  return writer.write(current_frame, current_mask, seqindex);
}



bool c_image_stacking_pipeline::save_ecc_video(int seqindex)
{
  if ( !_output_options.save_ecc_frames || !_frame_registration) {
    return true;
  }

  const cv::Mat & current_frame = _frame_registration->current_ecc_image();
  const cv::Mat & current_mask = _frame_registration->current_ecc_mask();
  const c_output_frame_writer_options & output_opts = _output_options.output_ecc_video_options;
  c_output_frame_writer & writer = _ecc_writer;

  if ( current_frame.empty() ) {
    return true;
  }

  const bool fOK =
      add_output_writer(writer, output_opts,
          ssprintf(".ecc%s",_generating_master_frame ? "-master" : ""),
          ".ser");

  if( !fOK ) {
    CF_ERROR("Can not open output writer '%s'",
        writer.filename().c_str());
    return false;
  }

  return writer.write(current_frame,current_mask, seqindex);
}

bool c_image_stacking_pipeline::save_eccflow_video(int seqindex)
{
  if ( !_output_options.save_eccflow_frames || !_frame_registration ) {
    return true;
  }

  const cv::Mat2f & uv = _frame_registration->eccflow().current_uv();
  const c_eccflow_output_frame_writer_options & output_opts = _output_options.output_eccflow_options;
  c_output_frame_writer & writer = _eccflow_writer;

  if ( uv.empty() ) {
    return true;
  }


  const bool fOK =
      add_output_writer(writer, output_opts,
          ssprintf(".uv%s",_generating_master_frame ? "-master" : ""),
          ".avi");

  if( !fOK ) {
    CF_ERROR("Can not open output writer '%s'",
        writer.filename().c_str());
    return false;
  }

  cv::Mat display;

  if ( strcasecmp(get_file_suffix(writer.filename()).c_str(), ".flo") == 0 ) {
    display = uv;
  }
  else {
    flow2HSV(uv, display, output_opts.hsv_max_motion);
  }

  if( !writer.write(display, cv::noArray(), seqindex) ) {
    CF_ERROR("writer.write() fails: %s",
        writer.filename().c_str());
    return false;
  }

  return true;
}

bool c_image_stacking_pipeline::save_aligned_video(const cv::Mat & current_frame, const cv::Mat & current_mask, int seqindex, enum COLORID colorid)
{
  if( _output_options.save_aligned_frames && !current_frame.empty() ) {

    const c_output_frame_writer_options & output_opts = _output_options.output_aligned_video_options;
    c_output_frame_writer & writer = _aligned_video_writer;

    bool fOK = add_output_writer(writer, output_opts,
        ssprintf(".aligned%s", _generating_master_frame ? "-master" : ""),
        ".ser");

    if( !fOK ) {
      CF_ERROR("Can not open output writer '%s'", writer.filename().c_str());
      return false;
    }

    if ( !writer.write(current_frame, cv::noArray(), seqindex, colorid)) {
      CF_ERROR("writer.write() fails. current_frame: %dx%d depth=%d channels=%d. current_mask: %dx%d depth=%d channels=%d. ",
          current_frame.cols, current_frame.rows, current_frame.depth(), current_frame.channels(),
          current_mask.cols, current_mask.rows, current_mask.depth(), current_mask.channels());
    }
  }

  if( _output_options.save_aligned_weights && !current_mask.empty() ) {

    const c_output_frame_writer_options & output_opts = _output_options.output_aligned_weights_options;
    c_output_frame_writer & writer = _aligned_weights_writer;

    bool fOK = add_output_writer(writer, output_opts,
        ssprintf(".aligned-weights%s", _generating_master_frame ? "-master" : ""),
        ".ser");

    if( !fOK ) {
      CF_ERROR("Can not open output writer '%s'", writer.filename().c_str());
      return false;
    }

    if ( !writer.write(current_mask, cv::noArray(), seqindex)) {
      CF_ERROR("writer.write() fails. current_frame: %dx%d depth=%d channels=%d. current_mask: %dx%d depth=%d channels=%d. ",
          current_frame.cols, current_frame.rows, current_frame.depth(), current_frame.channels(),
          current_mask.cols, current_mask.rows, current_mask.depth(), current_mask.channels());
      return false;
    }
  }

  return true;
}

bool c_image_stacking_pipeline::save_aligned_remap(const cv::Mat2f & rmap, int seqindex)
{
  if( _output_options.save_aligned_remap && !rmap.empty() ) {

    const c_output_frame_writer_options & output_opts = _output_options.output_aligned_remap_options;
    c_output_frame_writer & writer = _aligned_remap_writer;

    bool fOK = add_output_writer(writer, output_opts,
        ssprintf(".aligned-remap%s", _generating_master_frame ? "-master" : ""),
        ".ser");

    if( !fOK ) {
      CF_ERROR("Can not open output writer '%s'", writer.filename().c_str());
      return false;
    }

    if ( !writer.write(rmap, cv::noArray(), seqindex)) {
      CF_ERROR("writer.write() fails");
      return false;
    }
  }

  return true;
}


bool c_image_stacking_pipeline::save_incremental_video(int seqindex)
{
  if ( !_output_options.save_incremental_frames ) {
    return true;
  }

  cv::Mat current_frame, current_mask;
  if ( !_drizzle.compute(current_frame, current_mask) ) {
    CF_ERROR("_drizzle.compute() fails");
    return false;
  }

  if ( !current_frame.empty() ) {
    const c_output_frame_writer_options & output_opts = _output_options.output_incremental_video_options;
    c_output_frame_writer & writer = _incremental_video_writer;

    const bool fOK =
        add_output_writer(writer, output_opts,
            ssprintf(".incremental%s", _generating_master_frame ? "-master" : ""),
            ".ser");

    if( !fOK ) {
      CF_ERROR("Can not open output writer '%s'", writer.filename().c_str());
      return false;
    }

    if ( !writer.write(current_frame, cv::noArray(), seqindex) ) {
      CF_ERROR("writer.write() fails: '%s'", writer.filename().c_str());
      return false;
    }
  }

  if ( !current_mask.empty() ) {
    const c_output_frame_writer_options & output_opts = _output_options.output_incremental_weigths_options;
    c_output_frame_writer & writer = _incremental_weights_writer;

    const bool fOK =
        add_output_writer(writer, output_opts,
            ssprintf(".incremental-weights%s",_generating_master_frame ? "-master" : ""),
            ".ser");

    if( !fOK ) {
      CF_ERROR("Can not open output writer '%s'", writer.filename().c_str());
      return false;
    }

    if ( !writer.write(current_frame, cv::noArray(), seqindex) ) {
      CF_ERROR("writer.write() fails: '%s'", writer.filename().c_str());
      return false;
    }
  }

  return true;
}

bool c_image_stacking_pipeline::save_accumulation_masks_video(const cv::Mat & current_frame, const cv::Mat & current_mask, int seqindex)
{
  if ( !_output_options.save_accm ) {
    return true;
  }

  const c_output_frame_writer_options & output_opts = _output_options.output_accm_options;
  c_output_frame_writer & writer = _accumulation_masks_writer;

  const bool fOK =
      add_output_writer(writer, output_opts,
          ssprintf(".acc_masks%s",_generating_master_frame ? "-master" : ""),
          ".ser");

  if( !fOK ) {
    CF_ERROR("Can not open output writer '%s'",
        writer.filename().c_str());
    return false;
  }

  if ( !current_mask.empty() ) {
    if ( !writer.write(current_mask, cv::noArray(), seqindex) ) {
      CF_ERROR("writer.write() fails");
      return false;
    }
  }
  else {
    if ( !writer.write(cv::Mat1b(current_frame.size(), 255), cv::noArray(), seqindex) ) {
      CF_ERROR("writer.write() fails");
      return false;
    }
  }

  return true;
}


bool c_image_stacking_pipeline::save_sparse_matches_video(int seqindex)
{
  if ( !_output_options.save_sparse_matches_video || !_frame_registration->options().enable_feature_registration ) {
    return true;
  }

  const c_sparse_feature_extractor_and_matcher::sptr & sm = _frame_registration->sparse_feature_extractor_and_matcher();
  if ( !sm ) {
    return true;
  }

  const cv::Mat & current_feature_image =
      _frame_registration->current_feature_image();

  const cv::Mat & reference_feature_image =
      _frame_registration->reference_feature_image();

  const std::vector<cv::Point2f> & cps =
      sm->matched_current_positions();

  const std::vector<cv::Point2f> & rps =
      sm->matched_reference_positions();

  const cv::Size sizes[2] = {
      current_feature_image.size(),
      reference_feature_image.size(),
  };

  const int max_width =
      std::max(sizes[0].width, sizes[1].width);

  const cv::Size output_frame_size(2 * max_width,
      sizes[0].height+ sizes[1].height);

  cv::Mat3b output_frame(output_frame_size,
      cv::Vec3b(0, 0, 0));

  const cv::Rect ROI[4] = {
      cv::Rect(0, 0, sizes[0].width, sizes[0].height),
      cv::Rect(max_width, 0, sizes[0].width, sizes[0].height),

      cv::Rect(0, sizes[0].height, sizes[1].width, sizes[1].height),
      cv::Rect(max_width, sizes[0].height, sizes[1].width, sizes[1].height),
  };

  cv::Mat3b panes[4] = {
      output_frame(ROI[0]), output_frame(ROI[1]),
      output_frame(ROI[2]), output_frame(ROI[3]),
  };

  if ( current_feature_image.channels() == 3 ) {
    current_feature_image.copyTo(panes[0]);
    current_feature_image.copyTo(panes[1]);
  }
  else {
    cv::cvtColor(current_feature_image, panes[0], cv::COLOR_GRAY2BGR);
    cv::cvtColor(current_feature_image, panes[1], cv::COLOR_GRAY2BGR);
  }

  if ( reference_feature_image.channels() == 3 ) {
    reference_feature_image.copyTo(panes[2]);
    reference_feature_image.copyTo(panes[3]);
  }
  else {
    cv::cvtColor(reference_feature_image, panes[2], cv::COLOR_GRAY2BGR);
    cv::cvtColor(reference_feature_image, panes[3], cv::COLOR_GRAY2BGR);
  }

  const size_t num_matches =
      cps.size();

  for( size_t i = 0; i < num_matches; ++i ) {

    const cv::Point2f cp =
        cps[i];

    const cv::Point2f rp =
        rps[i];

    cv::line(output_frame, cv::Point2f(cp.x + ROI[0].x, cp.y + ROI[0].y),
        cv::Point2f(rp.x + ROI[2].x, rp.y + ROI[2].y),
        CV_RGB(rand() % 255, rand() % 255, rand() % 255), 1,
        cv::LINE_AA);
  }

  c_output_frame_writer & writer =
      _sparse_matches_video_writer;

  const c_output_frame_writer_options & output_opts =
      _output_options.output_sparse_matches_video_options;

  const bool fOK =
      add_output_writer(writer, output_opts,
          ssprintf(".sparse_matches%s",_generating_master_frame ? "-master" : ""),
          ".avi");

  if( !fOK ) {
    CF_ERROR("Can not open output writer '%s'",
        writer.filename().c_str());
    return false;
  }

  if( !writer.write(output_frame, cv::noArray(), seqindex) ) {
    CF_ERROR("writer.write() fails for '%s'", writer.filename().c_str());
    return false;
  }

  return true;
}

bool c_image_stacking_pipeline::flush_substack_frame(const cv::Mat & avg, const cv::Mat & w)
{
  if( !avg.empty() ) {

    if( !_substack_writer.is_open() ) {

      const bool fOk = add_output_writer(_substack_writer,
          _output_options.substack_output_options,
          "-substack",
          ".ser"); // Use .ser as default if not specified by user

      if( !fOk ) {
        // This is critical error, may be disk full or incorrect user parameters
        CF_ERROR("add_output_writer('%s') fails", _substack_writer.filename().c_str());
        return false;
      }
    }

    if( !_substack_writer.write(avg, w) ) {
      CF_ERROR("_substack_writer.write('%s') fails. disk full?", _substack_writer.filename().c_str());
      return false;
    }
  }

  return true;
}

