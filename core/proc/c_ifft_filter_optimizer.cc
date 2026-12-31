/*
 * c_ifft_filter_optimizer.cc
 *
 *  Created on: Dec 24, 2026
 *      Author: amyznikov
 */

#include "c_ifft_filter_optimizer.h"
#include <core/proc/fft.h>
#include <core/proc/morphology.h>
#include <core/proc/morphse.h>
#include <core/io/save_image.h>
#include <core/ssprintf.h>
#include <core/debug.h>

namespace {

class c_ifft_solver_callback :
    public c_damped_newtond_solver::callback
{
public:
  c_ifft_solver_callback() = default;

  bool setup(const cv::Mat1f & patch, c_ifft_filter_generator * gen, double gain,
      const c_ifft_filter_optimizer_options & opts)
  {
    if ( patch.empty() || !gen ) {
      return false;
    }

    _gen = gen;
    _opts = opts;
    _gain = gain;
    _iteration = 0;

    _fftSize = fftGetOptimalSize(patch.size(), cv::Size(0, 0), &_roi, true);
    if ( _fftSize.width < 16 || _fftSize.height < 16 ) {
      CF_ERROR("c_ifft_solver_callback::setup(): patch too small (%dx%d)", _fftSize.width, _fftSize.height);
      return false;
    }

    _Rmax = std::min(15, std::min(_fftSize.width, _fftSize.height) / 2 - 2);
    if ( _Rmax < 3 ) {
      CF_ERROR("c_ifft_solver_callback::setup(): Rmax too small (%d)", _Rmax);
      return false;
    }

    CF_DEBUG("ROI: %dx%d _fftSize: %dx%d _Rmax=%d lambda=%g _gain=%g",
        patch.cols, patch.rows, _fftSize.width, _fftSize.height, _Rmax, _opts.lambda, _gain);

    if ( !fftCopyMakeBorder(patch, _src_image, _fftSize, &_roi, cv::BORDER_REFLECT101) ) {
      CF_ERROR("fftCopyMakeBorder() fails");
      return false;
    }

//    morphological_internal_gradient(_src_image, _src_image,
//        morphse33(), cv::BORDER_REPLICATE);

    if ( _vlap.size() != _fftSize && !fftGenerateDiscreteLaplacianFilter(_vlap, _fftSize, false) ) {
      CF_ERROR("fftGenerateDiscreteLaplacianFilter() fails");
      return false;
    }

    if ( !fftPPSDecompositionCCS(_src_image, _vlap, _src_spec, cv::noArray()) ) {
      CF_ERROR("fftPPSDecompositionCCS() fails");
      return false;
    }

    return true;
  }

  bool compute(const std::vector<double> & params, double & fval,
      cv::Mat_<double> * /*g*/, bool * have_grad,
      cv::Mat_<double> * /*H*/, bool * have_hess) override
  {
    if ( have_grad ) {
      *have_grad = false;
    }
    if ( have_hess ) {
      *have_hess = false;
    }

    if ( !_gen->generate_inverse_filter(_filter, _fftSize, params, _gain) ) {
      CF_ERROR("generate_inverse_filter() fails");
      return false;
    }

    if ( !fftMulSpectrumCCS(_src_spec, _filter, _restored_spec) ) {
      CF_ERROR("fftMulSpectrumCCS() fails");
      return false;
    }

    cv::idft(_restored_spec, _restored_image, cv::DFT_REAL_OUTPUT | cv::DFT_SCALE);

//        morphological_internal_gradient(_restored_image, _restored_image,
//            morphse33(), cv::BORDER_REPLICATE);


    const double L1 = cv::norm(_restored_image, cv::NORM_L1);
    const double L2 = cv::norm(_restored_image, cv::NORM_L2);
    const double L12 = L1 / L2;

//    // Parameter bounds penalty
    double penalty = 0;
//    constexpr double bound_penalty_weight = 1e6;
//    if ( _opts.min_params.size() == params.size() ) {
//      for ( size_t i = 0; i < params.size(); ++i ) {
//        if ( params[i] < _opts.min_params[i] ) {
//          const double d = _opts.min_params[i] - params[i];
//          penalty += bound_penalty_weight * d * d;
//        }
//      }
//    }
//    if ( _opts.max_params.size() == params.size() ) {
//      for ( size_t i = 0; i < params.size(); ++i ) {
//        if ( params[i] > _opts.max_params[i] ) {
//          const double d = params[i] - _opts.max_params[i];
//          penalty += bound_penalty_weight * d * d;
//        }
//      }
//    }
//
//    fval = L12 + penalty;
    fval = L12;

    CF_DEBUG("[iter=%d] fwhm=%.4f gamma=%.4f -> L1=%12.6f L2=%12.6f L12=%12.6f penalty=%g fval=%g",
          _iteration, params[0], params[1], L1, L2, L12, penalty, fval);


    ++_iteration;
    return std::isfinite(fval);
  }

protected:
  c_ifft_filter_generator * _gen = nullptr;
  c_ifft_filter_optimizer_options _opts;
  double _gain = 6.0;
  int _Rmax = 12;
  cv::Rect _roi;
  cv::Size _fftSize;
  cv::Mat1f _vlap;
  cv::Mat1f _src_image;
  cv::Mat1f _src_spec;
  cv::Mat1f _filter;
  cv::Mat1f _restored_spec;
  cv::Mat1f _restored_image;
  int _iteration = 0;
};

} // namespace

bool c_ifft_filter_optimizer::optimize(const cv::Mat & blured_image_patch,
    c_ifft_filter_generator * inverse_filter_generator,
    std::vector<double> & params,
    double gain,
    const c_ifft_filter_optimizer_options & opts)
{
  if ( blured_image_patch.empty() || !inverse_filter_generator || params.empty() ) {
    CF_ERROR("Bad input: blured_image_patch.empty()=%d inverse_filter_generator=%p params.empty()=%d",
        blured_image_patch.empty(), (void *)inverse_filter_generator, params.empty());
    return false;
  }

  _solver.set_max_iterations(opts.max_iterations);
  _solver.set_epsx(opts.epsx);
  _solver.set_epsfn(opts.epsfn);
  _solver.set_gtol(opts.gtol);
  _solver.set_fd_step(opts.fd_step);
  _solver.set_initial_lambda(opts.initial_lambda);

  cv::Mat gray;
  if ( blured_image_patch.channels() == 1 ) {
    gray = blured_image_patch;
  }
  else {
    cv::cvtColor(blured_image_patch, gray, cv::COLOR_BGR2GRAY);
  }

  if ( gray.depth() != CV_32F ) {
    gray.convertTo(gray, CV_32F);
  }

  c_ifft_solver_callback cb;
  if ( !cb.setup(cv::Mat1f(gray), inverse_filter_generator, gain, opts) ) {
    CF_ERROR("c_ifft_solver_callback::setup() fails");
    return false;
  }

  CF_DEBUG("\n==================================\n"
      "INIT: fwhm=%g gamma=%g", params[0], params[1]);

  _solver.run(cb, params);

  CF_DEBUG("DN done: converged=%d stop=%d iters=%d fval=%g",
      _solver.converged(), (int)_solver.stop_reason(), _solver.iterations(), _solver.fval());

  return _solver.converged() || _solver.iterations() > 0;
}
