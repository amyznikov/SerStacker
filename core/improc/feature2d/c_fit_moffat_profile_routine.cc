/*
 * c_fit_moffat_profile_routine.cc
 *
 *  Created on: Dec 23, 2026
 *      Author: amyznikov
 */

#include "c_fit_moffat_profile_routine.h"
#include <core/proc/levmar3.h>
#include <core/proc/fft.h>
#include <opencv2/imgproc.hpp>
#include <core/debug.h>
#include <cmath>
#include <algorithm>
#include <vector>

template<>
const c_enum_member* members_of<c_fit_moffat_profile_routine::display_mode>()
{
  static const c_enum_member members[] = {
      { c_fit_moffat_profile_routine::DISPLAY_SOURCE, "SOURCE", "Keep source image" },
      { c_fit_moffat_profile_routine::DISPLAY_FILTERED, "FILTERED", "Preview inverse Moffat filter result inside ROI" },
      { c_fit_moffat_profile_routine::DISPLAY_MODEL, "MODEL", "Replace ROI with raw L2 Moffat model" },
      { c_fit_moffat_profile_routine::DISPLAY_SOURCE }
  };
  return members;
}

namespace {

inline double moffat_fwhm_to_alpha(double fwhm, double beta)
{
  return fwhm / (2.0 * std::sqrt(std::pow(2.0, 1.0 / beta) - 1.0));
}

inline double eval_moffat_point(double x, double y,
    double bg, double peak, double x0, double y0, double alpha, double beta)
{
  const double dx = x - x0;
  const double dy = y - y0;
  const double r2 = dx * dx + dy * dy;
  const double u = 1.0 + r2 / (alpha * alpha);
  return bg + peak * std::pow(u, -beta);
}

class moffat_levmar_callback:
    public c_levmar3d_solver::callback
{
public:
  const cv::Mat1d & patch;
  const cv::Mat1b & mask;
  const bool fix_beta;
  const double fixed_beta;

  moffat_levmar_callback(const cv::Mat1d & _patch, const cv::Mat1b & _mask,
      bool _fix_beta, double _fixed_beta) :
      patch(_patch),
      mask(_mask),
      fix_beta(_fix_beta),
      fixed_beta(_fixed_beta)
  {
  }

  double compute(const std::vector<double> & params,
      cv::Mat1d * H, cv::Mat1d * v,
      int * valid_points = nullptr) const final
  {
    const int n_params = fix_beta ? 5 : 6;

    const double bg = params[0];
    const double peak = params[1];
    const double x0 = params[2];
    const double y0 = params[3];
    const double fwhm = params[4];
    const double beta = fix_beta ? fixed_beta : params[5];

    const double max_dim = (double) std::max(patch.cols, patch.rows);
    if( !std::isfinite(bg) || !std::isfinite(peak) ||
        !std::isfinite(x0) || !std::isfinite(y0) ||
        !std::isfinite(fwhm) || !std::isfinite(beta) ||
        fwhm <= 0.2 || fwhm > 2.0 * max_dim ||
        beta <= 1.01 || beta > 20.0 ||
        x0 < 0.5 || x0 > patch.cols - 1.5 ||
        y0 < 0.5 || y0 > patch.rows - 1.5 ) {
      return -1.0;
    }

    const double two_pow = std::pow(2.0, 1.0 / beta);
    const double denom_sqrt = std::sqrt(two_pow - 1.0);
    const double alpha = fwhm / (2.0 * denom_sqrt);

    const double inv_a2 = 1.0 / (alpha * alpha);
    const double inv_a3 = inv_a2 / alpha;

    const double dalpha_dfwhm = alpha / fwhm;
    const double dalpha_dbeta = fix_beta ? 0.0 :
        (alpha * two_pow * std::log(2.0)) / (2.0 * beta * beta * (two_pow - 1.0));

    double rhs = 0.0;
    double h[6][6] = {};
    double g_vec[6] = {};
    int count = 0;

    for( int y = 0; y < patch.rows; ++y ) {
      const double * row_ptr = patch.ptr<double>(y);
      const uint8_t * mask_ptr = mask.empty() ? nullptr : mask.ptr<uint8_t>(y);

      const double dy = y - y0;
      const double dy2 = dy * dy;

      for( int x = 0; x < patch.cols; ++x ) {
        if( mask_ptr && !mask_ptr[x] ) {
          continue;
        }

        const double dx = x - x0;
        const double r2 = dx * dx + dy2;
        const double u = 1.0 + r2 * inv_a2;
        const double pow_neg_beta = std::pow(u, -beta);
        const double f = bg + peak * pow_neg_beta;
        const double err = f - row_ptr[x];

        rhs += err * err;
        ++count;

        if( H ) {
          const double factor = -peak * beta * std::pow(u, -beta - 1.0);
          const double df_dalpha = factor * (-2.0 * r2 * inv_a3);

          double J[6];
          J[0] = 1.0;
          J[1] = pow_neg_beta;
          J[2] = factor * (-2.0 * dx * inv_a2);
          J[3] = factor * (-2.0 * dy * inv_a2);
          J[4] = df_dalpha * dalpha_dfwhm;
          if( !fix_beta ) {
            J[5] = -peak * pow_neg_beta * std::log(u) + df_dalpha * dalpha_dbeta;
          }

          for( int i = 0; i < n_params; ++i ) {
            g_vec[i] += J[i] * err;
            for( int j = i; j < n_params; ++j ) {
              h[i][j] += J[i] * J[j];
            }
          }
        }
      }
    }

    if( valid_points ) {
      *valid_points = count;
    }

    if( H ) {
      H->create(n_params, n_params);
      v->create(n_params, 1);

      for( int i = 0; i < n_params; ++i ) {
        (*v)(i, 0) = g_vec[i];
        for( int j = 0; j < i; ++j ) {
          h[i][j] = h[j][i];
        }
        for( int j = 0; j < n_params; ++j ) {
          (*H)(i, j) = h[i][j];
        }
      }
    }

    return rhs;
  }
};

bool extract_roi_patch(const cv::Mat & src, const cv::Mat & src_mask,
    const cv::Rect & rc, int channel,
    cv::Mat1d & patch, cv::Mat1b & patch_mask)
{
  const cv::Mat roi = src(rc);
  patch.create(rc.size());

  if( roi.channels() == 1 ) {
    roi.convertTo(patch, CV_64F);
  }
  else if( channel >= 0 ) {
    cv::Mat ch;
    cv::extractChannel(roi, ch, channel);
    ch.convertTo(patch, CV_64F);
  }
  else {
    std::vector<cv::Mat> chs;
    cv::split(roi, chs);
    patch.setTo(0.0);
    cv::Mat1d tmp;
    for( const cv::Mat & c : chs ) {
      c.convertTo(tmp, CV_64F);
      patch += tmp;
    }
    patch /= (double) chs.size();
  }

  if( src_mask.empty() ) {
    patch_mask.release();
  }
  else if( src_mask.depth() == CV_8U ) {
    patch_mask = src_mask(rc).clone();
  }
  else {
    cv::compare(src_mask(rc), 0, patch_mask, cv::CMP_NE);
  }

  for( int y = 0; y < patch.rows; ++y ) {
    const double * row = patch.ptr<double>(y);
    const uint8_t * mrow = patch_mask.empty() ? nullptr : patch_mask.ptr<uint8_t>(y);
    for( int x = 0; x < patch.cols; ++x ) {
      if( mrow && !mrow[x] ) {
        continue;
      }
      if( !std::isfinite(row[x]) ) {
        CF_ERROR("Non-finite pixel value (%g) at ROI offset (%d, %d)", row[x], x, y);
        return false;
      }
    }
  }

  return true;
}

bool estimate_initial_params(const cv::Mat1d & patch, const cv::Mat1b & patch_mask,
    double init_fwhm, double init_beta, bool fix_beta, double min_snr,
    double & bg_std_out, std::vector<double> & params)
{
  double min_val = 0.0, max_val = 0.0;
  cv::Point max_loc;
  cv::minMaxLoc(patch, &min_val, &max_val, nullptr, &max_loc, patch_mask);

  if( max_loc.x <= 1 || max_loc.x >= patch.cols - 2 ||
      max_loc.y <= 1 || max_loc.y >= patch.rows - 2 ) {
    CF_ERROR("Peak at (%d, %d) lies on the ROI border: no isolated star inside ROI",
        max_loc.x, max_loc.y);
    return false;
  }

  double bg_mean = 0.0;
  double bg_m2 = 0.0;
  int bg_cnt = 0;

  for( int y = 0; y < patch.rows; ++y ) {
    const double * row = patch.ptr<double>(y);
    const uint8_t * mrow = patch_mask.empty() ? nullptr : patch_mask.ptr<uint8_t>(y);
    for( int x = 0; x < patch.cols; ++x ) {
      if( x == 0 || y == 0 || x == patch.cols - 1 || y == patch.rows - 1 ) {
        if( !mrow || mrow[x] ) {
          ++bg_cnt;
          const double delta = row[x] - bg_mean;
          bg_mean += delta / bg_cnt;
          bg_m2 += delta * (row[x] - bg_mean);
        }
      }
    }
  }

  const double bg0 = (bg_cnt > 0) ? bg_mean : min_val;
  const double bg_std = (bg_cnt > 1) ? std::sqrt(bg_m2 / (bg_cnt - 1)) : 0.0;
  const double pk0 = max_val - bg0;
  bg_std_out = bg_std;

  if( pk0 <= 0.0 ) {
    CF_ERROR("No positive peak above background in ROI (min=%g, max=%g, bg=%g)",
        min_val, max_val, bg0);
    return false;
  }

  if( min_snr > 0.0 && bg_std > 0.0 && pk0 < min_snr * bg_std ) {
    CF_ERROR("Low peak SNR=%.2f < min_snr=%.2f (peak=%g, bg_std=%g): no star detected in ROI",
        pk0 / bg_std, min_snr, pk0, bg_std);
    return false;
  }

  const int r_win = std::max(3, (int) std::ceil(1.5 * init_fwhm));
  const int x_begin = std::max(0, max_loc.x - r_win);
  const int x_end = std::min(patch.cols, max_loc.x + r_win + 1);
  const int y_begin = std::max(0, max_loc.y - r_win);
  const int y_end = std::min(patch.rows, max_loc.y + r_win + 1);
  const double thresh = bg0 + 0.1 * pk0;

  double m00 = 0.0, m10 = 0.0, m01 = 0.0;
  for( int y = y_begin; y < y_end; ++y ) {
    const double * row = patch.ptr<double>(y);
    const uint8_t * mrow = patch_mask.empty() ? nullptr : patch_mask.ptr<uint8_t>(y);
    for( int x = x_begin; x < x_end; ++x ) {
      if( mrow && !mrow[x] ) {
        continue;
      }
      if( row[x] > thresh ) {
        const double w = row[x] - bg0;
        m00 += w;
        m10 += x * w;
        m01 += y * w;
      }
    }
  }

  const double x0_init = (m00 > 0.0) ? (m10 / m00) : (double) max_loc.x;
  const double y0_init = (m00 > 0.0) ? (m01 / m00) : (double) max_loc.y;

  if( fix_beta ) {
    params = { bg0, pk0, x0_init, y0_init, init_fwhm };
  }
  else {
    params = { bg0, pk0, x0_init, y0_init, init_fwhm, init_beta };
  }

  return true;
}

bool optimize_inverse_filter_params(double filter_gain, bool fix_beta, double fixed_beta,
    c_fit_moffat_profile_routine::moffat_fit_result & res)
{
  const int Nw = 80;
  const int Nr = 64;
  const double w_max = CV_PI;
  const double dw = w_max / Nw;
  const double r_max = std::max(8.0, 3.0 * res.meas_fwhm);
  const double dr = r_max / (Nr - 1);

  auto eval_mtf = [](double alpha, double beta, double w) -> double {
    const double r = alpha * w;
    if ( r <= 0.0 ) {
      return 1.0;
    }
    const double nu = beta - 1.0;
    if ( r > 40.0 + 2.0 * nu ) {
      return 0.0;
    }
    return (std::pow(2.0, 1.0 - nu) / std::tgamma(nu)) * std::pow(r, nu) * std::cyl_bessel_k(nu, r);
  };

  // Precompute frequency grid, observed Moffat MTF, and Bessel J0 kernel table once
  std::vector<double> w(Nw), w_dw(Nw), H_obs(Nw);
  cv::Mat1d J0(Nr, Nw);

  const double alpha_obs = moffat_fwhm_to_alpha(res.meas_fwhm, res.meas_beta);
  for( int k = 0; k < Nw; ++k ) {
    w[k] = (k + 0.5) * dw;
    w_dw[k] = w[k] * dw;
    H_obs[k] = eval_mtf(alpha_obs, res.meas_beta, w[k]);
  }
  for( int j = 0; j < Nr; ++j ) {
    const double r = j * dr;
    double * jrow = J0[j];
    for( int k = 0; k < Nw; ++k ) {
      jrow[k] = std::cyl_bessel_j(0.0, w[k] * r);
    }
  }

  const double eps = 1.0 / (filter_gain * filter_gain);
  const double num = 1.0 + eps;
  std::vector<double> S(Nw), I_out(Nr);

  auto eval_candidate = [&](double cand_fwhm, double cand_beta,
      double & out_fwhm, double & min_dip_rel, double & loss) {
        const double alpha_f = moffat_fwhm_to_alpha(cand_fwhm, cand_beta);
        for ( int k = 0; k < Nw; ++k ) {
          const double Hf = eval_mtf(alpha_f, cand_beta, w[k]);
          const double W = std::sqrt(num / (Hf * Hf + eps));
          S[k] = H_obs[k] * W * w_dw[k];
        }

        for ( int j = 0; j < Nr; ++j ) {
          const double * jrow = J0[j];
          double sum = 0.0;
          for ( int k = 0; k < Nw; ++k ) {
            sum += S[k] * jrow[k];
          }
          I_out[j] = sum;
        }

        const double peak = I_out[0];
        if ( peak <= 0.0 ) {
          loss = 1e30;
          return;
        }

        double min_val = peak;
        double r_half = r_max;
        double ripple_penalty = 0.0;

        for ( int j = 1; j < Nr; ++j ) {
          if ( I_out[j] < min_val ) {
            min_val = I_out[j];
          }
          if ( I_out[j] > I_out[j - 1] ) {
            const double bump = (I_out[j] - I_out[j - 1]) / peak;
            ripple_penalty += bump * bump;
          }
          if ( r_half == r_max && I_out[j] <= 0.5 * peak ) {
            const double t = (0.5 * peak - I_out[j - 1]) / (I_out[j] - I_out[j - 1]);
            r_half = ((j - 1) + t) * dr;
          }
        }

        out_fwhm = 2.0 * r_half;
        min_dip_rel = min_val / peak;

        // Strict zero-undershoot barrier (no negative dark rings around smooth PSF)
      const double dip_excess = std::max(0.0, -min_dip_rel);
      const double barrier = (dip_excess > 0.0) ? (100.0 + 1e8 * dip_excess * dip_excess) : 0.0;

      loss = out_fwhm + 2000.0 * ripple_penalty + barrier;
    };

  double best_fwhm = 0.5 * res.meas_fwhm;
  double best_beta = fix_beta ? fixed_beta : std::min(res.meas_beta, 2.2);
  double best_out_fwhm = res.meas_fwhm;
  double best_dip = 0.0;
  double best_loss = 1e30;

  std::vector<double> beta_grid;
  if( fix_beta ) {
    beta_grid = { fixed_beta };
  }
  else {
    beta_grid = { 1.4, 1.7, 2.0, 2.3, 2.7, 3.2, 3.8, res.meas_beta };
  }

  for( double bf : beta_grid ) {
    if( bf <= 1.05 || bf > 15.0 ) {
      continue;
    }

    const int n_coarse = 12;
    const double f_min = 0.25 * res.meas_fwhm;
    const double f_max = 1.10 * res.meas_fwhm;
    double local_best_f = f_min;
    double local_best_loss = 1e30;

    for( int i = 0; i <= n_coarse; ++i ) {
      const double cf = f_min + (f_max - f_min) * i / n_coarse;
      double out_fw = 0.0, dip = 0.0, loss = 1e30;
      eval_candidate(cf, bf, out_fw, dip, loss);
      if( loss < local_best_loss ) {
        local_best_loss = loss;
        local_best_f = cf;
      }
      if( loss < best_loss ) {
        best_loss = loss;
        best_fwhm = cf;
        best_beta = bf;
        best_out_fwhm = out_fw;
        best_dip = dip;
      }
    }

    double lo = std::max(f_min, local_best_f - (f_max - f_min) / n_coarse);
    double hi = std::min(f_max, local_best_f + (f_max - f_min) / n_coarse);
    for( int it = 0; it < 12; ++it ) {
      const double m1 = lo + (hi - lo) / 3.0;
      const double m2 = hi - (hi - lo) / 3.0;
      double fw1 = 0.0, dip1 = 0.0, l1 = 1e30;
      double fw2 = 0.0, dip2 = 0.0, l2 = 1e30;
      eval_candidate(m1, bf, fw1, dip1, l1);
      eval_candidate(m2, bf, fw2, dip2, l2);

      if( l1 < best_loss ) {
        best_loss = l1;
        best_fwhm = m1;
        best_beta = bf;
        best_out_fwhm = fw1;
        best_dip = dip1;
      }
      if( l2 < best_loss ) {
        best_loss = l2;
        best_fwhm = m2;
        best_beta = bf;
        best_out_fwhm = fw2;
        best_dip = dip2;
      }

      if( l1 < l2 ) {
        hi = m2;
      }
      else {
        lo = m1;
      }
    }
  }

  res.opt_fwhm = best_fwhm;
  res.opt_beta = best_beta;
  res.out_fwhm = best_out_fwhm;
  res.min_undershoot = best_dip;
  return true;
}

void render_filtered_preview(const cv::Mat1d & patch, const cv::Mat1b & patch_mask,
    double bg, double meas_fwhm, double opt_fwhm, double opt_beta, double filter_gain,
    cv::Mat1d & filtered_roi_out)
{
  const int pad = std::max(16, cvRound(2.0 * meas_fwhm));
  cv::Rect roi_in_fft;
  const cv::Size fftSize = fftGetOptimalSize(patch.size(), cv::Size(pad, pad), &roi_in_fft, true);

  cv::Mat1f src_f(patch.size());
  for( int y = 0; y < patch.rows; ++y ) {
    const double * srow = patch[y];
    const uint8_t * mrow = patch_mask.empty() ? nullptr : patch_mask[y];
    float * drow = src_f[y];
    for( int x = 0; x < patch.cols; ++x ) {
      drow[x] = (mrow && !mrow[x]) ? 0.0f : float(srow[x] - bg);
    }
  }

  cv::Mat1f padded, F, idft_out;
  cv::Mat2f spec, spec_mul;

  fftCopyMakeBorder(src_f, padded, fftSize, &roi_in_fft, cv::BORDER_REFLECT_101);
  cv::dft(padded, spec, cv::DFT_COMPLEX_OUTPUT);

  if( !fftGenerateMoffatFilter(F, fftSize, opt_fwhm, opt_beta, filter_gain, true, false) ) {
    patch.copyTo(filtered_roi_out);
    return;
  }

  fftMulSpectrum(spec, F, spec_mul);
  cv::idft(spec_mul, idft_out, cv::DFT_REAL_OUTPUT | cv::DFT_SCALE);
  const cv::Mat1f roi_f = idft_out(roi_in_fft);

  filtered_roi_out.create(patch.size());
  for( int y = 0; y < patch.rows; ++y ) {
    const float * rptr = roi_f[y];
    double * dptr = filtered_roi_out[y];
    for( int x = 0; x < patch.cols; ++x ) {
      dptr[x] = (double) rptr[x] + bg;
    }
  }
}

bool fit_moffat_patch(const cv::Mat1d & patch, const cv::Mat1b & patch_mask,
    double init_fwhm, double init_beta, bool fix_beta, double min_snr,
    double filter_gain, int max_iterations, double eps,
    c_fit_moffat_profile_routine::moffat_fit_result & res,
    cv::Mat1d * filtered_roi_out = nullptr)
{
  std::vector<double> params;
  double bg_std = 0.0;
  if( !estimate_initial_params(patch, patch_mask, init_fwhm, init_beta, fix_beta, min_snr, bg_std, params) ) {
    return false;
  }

  moffat_levmar_callback cb(patch, patch_mask, fix_beta, init_beta);
  c_levmar3d_solver solver(max_iterations, eps);
  res.iterations = solver.run(cb, params);
  res.converged = solver.converged();

  if( solver.rhs() < 0.0 || !std::isfinite(solver.rhs()) ||
      solver.stop_reason() == c_levmar3d_solver::STOP_REASON_BAD_HESSIAN ||
      solver.stop_reason() == c_levmar3d_solver::STOP_REASON_BAD_RHS ||
      solver.stop_reason() == c_levmar3d_solver::STOP_REASON_BAD_DP ) {
    CF_ERROR("Moffat solver failed (stop_reason=%d, iterations=%d, rhs=%g)",
        (int )solver.stop_reason(), res.iterations, solver.rhs());
    return false;
  }

  res.bg = params[0];
  res.bg_std = bg_std;
  res.peak = params[1];
  res.x0 = params[2];
  res.y0 = params[3];
  res.meas_fwhm = params[4];
  res.meas_beta = fix_beta ? init_beta : params[5];
  res.rmse = solver.rmse();

  if( res.peak <= 0.0 || res.meas_fwhm >= std::min(patch.cols, patch.rows) ) {
    CF_ERROR("Fitted profile is not a valid star (peak=%g, FWHM=%.2f px in %dx%d ROI)",
        res.peak, res.meas_fwhm, patch.cols, patch.rows);
    return false;
  }

  if( !optimize_inverse_filter_params(filter_gain, fix_beta, init_beta, res) ) {
    return false;
  }

  if( filtered_roi_out ) {
    render_filtered_preview(patch, patch_mask,
        res.bg, res.meas_fwhm, res.opt_fwhm, res.opt_beta, filter_gain, *filtered_roi_out);
  }

  return true;
}

void write_output_roi(cv::InputOutputArray image, const cv::Rect & rc,
    const c_fit_moffat_profile_routine::moffat_fit_result & fit,
    const cv::Mat1d & filtered_roi,
    c_fit_moffat_profile_routine::display_mode mode)
{
  cv::Mat1d out_roi(rc.size());

  if( mode == c_fit_moffat_profile_routine::DISPLAY_FILTERED && !filtered_roi.empty() ) {
    filtered_roi.copyTo(out_roi);
  }
  else {
    const double alpha = moffat_fwhm_to_alpha(fit.meas_fwhm, fit.meas_beta);
    for( int y = 0; y < out_roi.rows; ++y ) {
      double * dst_row = out_roi[y];
      for( int x = 0; x < out_roi.cols; ++x ) {
        dst_row[x] = eval_moffat_point(x, y, fit.bg, fit.peak, fit.x0, fit.y0, alpha, fit.meas_beta);
      }
    }
  }

  cv::Mat dst = image.getMat();
  cv::Mat roi_dst = dst(rc);

  if( dst.channels() == 1 ) {
    out_roi.convertTo(roi_dst, dst.depth());
  }
  else {
    cv::Mat ch_converted;
    out_roi.convertTo(ch_converted, dst.depth());
    std::vector<cv::Mat> chs(dst.channels(), ch_converted);
    cv::merge(chs, roi_dst);
  }
}

void draw_moffat_overlay(cv::InputOutputArray image, const cv::Rect & rc,
    const c_fit_moffat_profile_routine::moffat_fit_result & fit,
    double global_x0, double global_y0)
{
  cv::Mat src = image.getMat();
  cv::Mat vis;

  if( src.channels() == 1 ) {
    cv::cvtColor(src, vis, cv::COLOR_GRAY2BGR);
  }
  else {
    vis = src.clone();
  }

  double max_v = 255.0;
  if( vis.depth() == CV_16U ) {
    max_v = 65535.0;
  }
  else if( vis.depth() == CV_32F || vis.depth() == CV_64F ) {
    max_v = fit.bg + fit.peak;
    if( max_v <= 0.0 ) {
      max_v = 1.0;
    }
  }

  const cv::Scalar color_roi(0, max_v, 0);
  const cv::Scalar color_fit(0, 0, max_v);

  cv::rectangle(vis, rc, color_roi, 1, cv::LINE_AA);

  const cv::Point center(cvRound(global_x0), cvRound(global_y0));
  cv::drawMarker(vis, center, color_fit, cv::MARKER_CROSS, 11, 1, cv::LINE_AA);

  const int radius = std::max(1, cvRound(0.5 * fit.out_fwhm));
  cv::circle(vis, center, radius, color_fit, 1, cv::LINE_AA);

  image.move(vis);
}

} // namespace

void c_fit_moffat_profile_routine::getcontrols(c_control_list & ctls, const ctlbind_context & ctx)
{
  ctlbind(ctls, "display_mode", ctx(&this_class::_display_mode),
      "Output mode: SOURCE, FILTERED (preview deconvolution), or MODEL");
  ctlbind(ctls, "filter_gain", ctx(&this_class::_filter_gain),
      "Target inverse filter gain (> 1) used to optimize filter parameters");
  ctlbind(ctls, "init_fwhm", ctx(&this_class::_init_fwhm), "Initial Moffat FWHM (pixels, > 0)");
  ctlbind(ctls, "init_beta", ctx(&this_class::_init_beta), "Initial Moffat tail exponent beta (> 1)");
  ctlbind(ctls, "fix_beta", ctx(&this_class::_fix_beta), "Keep beta fixed during optimization");
  ctlbind(ctls, "min_snr", ctx(&this_class::_min_snr), "Minimum peak SNR above background noise (0 to disable)");
  ctlbind(ctls, "max_iterations", ctx(&this_class::_max_iterations), "Maximum Levenberg-Marquardt iterations");
  ctlbind(ctls, "eps", ctx(&this_class::_eps), "Convergence tolerance (> 0)");
  ctlbind(ctls, "channel", ctx(&this_class::_channel), "Channel index to fit (-1 = mean across channels)");
  ctlbind(ctls, "max_roi_size", ctx(&this_class::_max_roi_size), "Maximum allowed ROI width/height in pixels");
  ctlbind(ctls, "draw_overlay", ctx(&this_class::_draw_overlay),
      "Draw fitted centroid and output FWHM circle on output image");
}

bool c_fit_moffat_profile_routine::serialize(c_config_setting settings, bool save)
{
  if( !base::serialize(settings, save) ) {
    return false;
  }
  SERIALIZE_OPTION(settings, save, *this, _display_mode);
  SERIALIZE_OPTION(settings, save, *this, _filter_gain);
  SERIALIZE_OPTION(settings, save, *this, _init_fwhm);
  SERIALIZE_OPTION(settings, save, *this, _init_beta);
  SERIALIZE_OPTION(settings, save, *this, _fix_beta);
  SERIALIZE_OPTION(settings, save, *this, _min_snr);
  SERIALIZE_OPTION(settings, save, *this, _max_iterations);
  SERIALIZE_OPTION(settings, save, *this, _eps);
  SERIALIZE_OPTION(settings, save, *this, _channel);
  SERIALIZE_OPTION(settings, save, *this, _max_roi_size);
  SERIALIZE_OPTION(settings, save, *this, _draw_overlay);
  return true;
}

bool c_fit_moffat_profile_routine::process(cv::InputOutputArray image, cv::InputOutputArray mask)
{
  if( image.empty() ) {
    return true;
  }

  if( !std::isfinite(_filter_gain) || _filter_gain <= 1.0 ) {
    CF_ERROR("Invalid filter_gain=%g: must be finite and > 1.0", _filter_gain);
    return false;
  }
  if( !std::isfinite(_init_fwhm) || _init_fwhm <= 0.0 ) {
    CF_ERROR("Invalid init_fwhm=%g: must be finite and > 0", _init_fwhm);
    return false;
  }
  if( !std::isfinite(_init_beta) || _init_beta <= 1.0 ) {
    CF_ERROR("Invalid init_beta=%g: must be finite and > 1.0", _init_beta);
    return false;
  }
  if( !std::isfinite(_min_snr) || _min_snr < 0.0 ) {
    CF_ERROR("Invalid min_snr=%g: must be finite and >= 0", _min_snr);
    return false;
  }
  if( _max_iterations < 1 || _max_iterations > 10000 ) {
    CF_ERROR("Invalid max_iterations=%d: must be in [1..10000]", _max_iterations);
    return false;
  }
  if( !std::isfinite(_eps) || _eps <= 0.0 ) {
    CF_ERROR("Invalid eps=%g: must be finite and > 0", _eps);
    return false;
  }
  if( _max_roi_size < 5 ) {
    CF_ERROR("Invalid max_roi_size=%d: must be >= 5", _max_roi_size);
    return false;
  }

  const cv::Mat src = image.getMat();
  if( _channel < -1 || _channel >= src.channels() ) {
    CF_ERROR("Invalid channel=%d: image has %d channel(s) (use -1 for channel mean)",
        _channel, src.channels());
    return false;
  }

  if( !mask.empty() ) {
    if( mask.size() != src.size() || mask.channels() != 1 ) {
      CF_ERROR("Invalid mask (%dx%d, ch=%d): must be single-channel %dx%d",
          mask.cols(), mask.rows(), mask.channels(), src.cols, src.rows);
      return false;
    }
  }

  cv::Rect rc;
  if( !ctlbind_get_roi(&rc) ) {
    CF_ERROR("No ROI selected");
    return false;
  }
  if( rc.width <= 0 || rc.height <= 0 ) {
    CF_ERROR("Selected ROI is empty (%dx%d)", rc.width, rc.height);
    return false;
  }

  const cv::Rect bounds(0, 0, src.cols, src.rows);
  if( (rc & bounds) != rc ) {
    CF_ERROR("Selected ROI (%d,%d %dx%d) exceeds image bounds (%dx%d)",
        rc.x, rc.y, rc.width, rc.height, src.cols, src.rows);
    return false;
  }
  if( rc.width < 5 || rc.height < 5 ) {
    CF_ERROR("Selected ROI (%dx%d) is too small: minimum 5x5 pixels required",
        rc.width, rc.height);
    return false;
  }
  if( rc.width > _max_roi_size || rc.height > _max_roi_size ) {
    CF_ERROR("Selected ROI (%dx%d) exceeds max_roi_size=%d",
        rc.width, rc.height, _max_roi_size);
    return false;
  }
  cv::Mat1d patch;
  cv::Mat1b patch_mask;
  const cv::Mat src_mask = mask.empty() ? cv::Mat() : mask.getMat();
  if( !extract_roi_patch(src, src_mask, rc, _channel, patch, patch_mask) ) {
    return false;
  }
  const int min_pixels = _fix_beta ? 5 : 6;
  const int valid_pixels = patch_mask.empty() ? (int) patch.total() : cv::countNonZero(patch_mask);
  if( valid_pixels < min_pixels ) {
    CF_ERROR("Insufficient valid pixels in ROI: %d (minimum %d required)",
        valid_pixels, min_pixels);
    return false;
  }
  moffat_fit_result fit;
  cv::Mat1d filtered_roi;
  if( !fit_moffat_patch(patch, patch_mask, _init_fwhm, _init_beta, _fix_beta,
      _min_snr, _filter_gain, _max_iterations, _eps, fit,
      (_display_mode == DISPLAY_FILTERED) ? &filtered_roi : nullptr) ) {
    return false;
  }
  const double global_x0 = rc.x + fit.x0;
  const double global_y0 = rc.y + fit.y0;
  CF_DEBUG("Moffat inverse optimizer [ROI=(%d,%d %dx%d), gain=%g]: "
      "Optimal Filter -> FWHM=%.3f, beta=%.3f (out_FWHM=%.3f px, undershoot=%.2f%%) | "
      "Measured PSF -> x0=%.3f, y0=%.3f, FWHM=%.3f, beta=%.3f, bg=%.6g, peak=%.6g",
      rc.x, rc.y, rc.width, rc.height, _filter_gain,
      fit.opt_fwhm, fit.opt_beta, fit.out_fwhm, 100.0 * fit.min_undershoot,
      global_x0, global_y0, fit.meas_fwhm, fit.meas_beta, fit.bg, fit.peak);
  if( _display_mode != DISPLAY_SOURCE ) {
    write_output_roi(image, rc, fit, filtered_roi, _display_mode);
  }
  if( _draw_overlay ) {
    draw_moffat_overlay(image, rc, fit, global_x0, global_y0);
  }
  return true;
}

