/*
 * fft.h
 *
 *  Created on: Oct 21, 2020
 *      Author: amyznikov
 *
 */

#ifndef __fft_h__
#define __fft_h__

#include <opencv2/opencv.hpp>

cv::Size fftGetOptimalSize(const cv::Size & imageSize,
    cv::Size psfRadius = cv::Size(0, 0),
    cv::Rect * roirc  = nullptr,
    bool forceEvenSize = true);

// Adjust rectangular ROI of the planet to an optimal square shape for FFT
cv::Rect fftGetOptimalSquaredROI(const cv::Size & imageSize,
    const cv::Rect & rawROI);

bool fftCopyMakeBorder(cv::InputArray src,
    cv::OutputArray dst,
    const cv::Size & fftSize,
    cv::Rect * outrc = nullptr,
    cv::BorderTypes borderType = cv::BORDER_REFLECT101);

void fftSwapQuadrants(cv::InputOutputArray spec);
void fftSwapQuadrants(cv::InputArray src, cv::OutputArray dst);

bool fftImageToSpectrum(cv::InputArray _src, cv::OutputArray _dst,
    const cv::Size & fftSize,
    bool centerDC = true);

/* Magnitude = sqrt(Re^2 + Im^2) */
bool fftSpectrumMagnitude(cv::InputArray cmplxSpectrum,
    cv::OutputArray outputSpectrumMagnitude,
    bool swapQuadrants = false);

/**
 * CV_32FC1 CCS input -> CV_32FC1 Polar Magnitude output
 * Single-Pass CCS Unpack + Polar Magnitude Conversion
 * Input:  CV_32FC1 CCS Packed Spectrum
 * Output: CV_32FC1 Polar Spectrum Magnitude
 * */
bool fftSpectrumMagnitudeCCS(cv::InputArray _ccsSpectrum, cv::OutputArray _polarMagnitude,
    bool centerDC = false);

/* Power = Re^2 + Im^2 */
bool fftSpectrumPower(cv::InputArray cmplxSpectrum,
    cv::OutputArray outputSpectrumPower,
    bool swapQuadrants = false);

/**
 * CV_32FC1 CCS input -> CV_32FC1 Power output
 * Single-Pass CCS Unpack + Power Computation
 * Input:  CV_32FC1 CCS Packed Spectrum
 * Output: CV_32FC1 Spectrum Power
 * */
bool fftSpectrumPowerCCS(cv::InputArray _ccsSpectrum, cv::OutputArray _polarPower,
    bool centerDC = false);

bool fftSpectrumPhase(cv::InputArray src,
    cv::OutputArray dst);

// DFT Radial Profile for unpacked spectrum module
// The DC is assumed at center cx = cols / 2,  cy = rows / 2
bool fftRadialProfile(const cv::Mat1f & spectrumModule,
    cv::Mat1f & output_profile);

// DFT Radial Profile for packed OpenCV CCS spectrum module.
bool fftRadialProfileCCS(const cv::Mat1f & ccsSpectrum,
    cv::Mat1f & outputProfile);

// DFT Radial Profile for packed OpenCV CCS spectrum power^0.5.
bool fftRadialProfileCCS2(const cv::Mat1f & ccsSpectrum,
    cv::Mat1f & outputProfile);

// The DC is assumed at center cx = cols / 2,  cy = rows / 2
void fftRadialProfileToImage(const cv::Mat1f & radialProfile,
    const cv::Size & outputImageSize,
    cv::Mat1f & outputImage);

/**
 * CV_32FC2 complex input -> CV_32FC2 Polar (mag/phase) output
 * */
bool fftSpectrumToPolar(cv::InputOutputArray complexSpectrum);
bool fftSpectrumToPolar(cv::InputArray spectrumCart, cv::OutputArray spectrumPolar);

/**
 * CV_32FC2 Polar (mag/phase) input -> CV_32FC2 complex output
 * */
bool fftSpectrumPolarToCart(cv::InputArray _polar, cv::OutputArray _cart);

/**
 * CV_32FC1 CCS input -> CV_32FC2 Polar (mag/phase) output
 * */
bool fftSpectrumToPolarCCS(cv::InputArray _ccsSpectrum, cv::OutputArray _polarSpectrum,
    bool centerDC = false);

// Space Isotropic Gaussian
bool fftGenerateGaussianFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double sigma_space = 2.0, double gain = 1.0,
    bool centerDC = true);

// Space Isotropic Generalized Frequency Gaussian parameterized by FWHM and shape exponent gamma:
// H(w) = exp( -((sigma_space * w / sqrt(2))^gamma) ), where sigma_space = fwhm / (2 * sqrt(2 * ln(2)))
// gamma = 2.0 -> standard Gaussian, gamma = 5/3 -> Kolmogorov turbulence, gamma = 1.0 -> Cauchy/Lorentz
bool fftGenerateGeneralizedGaussianFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double fwhm, double gamma, double gain,
    bool inverse, bool centerDC);

/**
 * Space Isotropic Fractional Laplacian-of-Gaussian (Gamma-spectrum) Band-Pass Filter:
 * H(w) = (w^2 / w0^2)^alpha * exp(alpha * (1 - w^2 / w0^2)), where w0 = 2*PI / peak_scale.
 *
 * @param dst         Output 2D single-channel matrix (CV_32FC1).
 * @param fftSize     FFT matrix size.
 * @param peak_scale  Characteristic spatial period/scale in pixels where response peaks (H = gain).
 * @param order       Filter order alpha (> 0). Controls bandwidth and low-frequency roll-off (~ w^(2*alpha)).
 *                    alpha = 1.0 corresponds to standard Laplacian of Gaussian (LoG).
 * @param gain        Peak gain at peak_scale.
 * @param centerDC    If true, DC is at (w/2, h/2); otherwise at (0, 0).
 */
bool fftGenerateFractionalLoGBandFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double peak_scale, double order, double gain, bool centerDC);

// Space Isotropic Exponential
// PSF ~ exp(-r / lambda_space)
bool fftGenerateExponentialFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double lambda_space, double gain,
    bool centerDC = true);

// Butterworth's formula: 1.0 / (1.0 + (r / rc)^(n))
bool fftGenerateButterworthFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double cutoff, int order = 2, double gain = 1,
    bool centerDC = true);

// Space Isotropic Butterworth Band-Pass / Band-Reject Filter.
bool fftGenerateButterworthBandFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double grain_size, double grain_band, int order, double gain,
    bool inverse, bool centerDC);

// Space Isotropic Moffat parameterized by FWHM
// alpha = 0.5 * fwhm / sqrt(pow(2.0, 1.0 / beta) - 1.0)
// PSF ~ (1 + (r / alpha_space)^2)^(-beta)
bool fftGenerateMoffatFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double fwhm, double beta, double gain,
    bool inverse, bool centerDC);

bool fftGenerateLaplacianFilter(cv::OutputArray dst, const cv::Size & fftSize, double gain = 1.0,
    bool centerDC = true);

bool fftGenerateRampFilter(cv::OutputArray dst, const cv::Size & fftSize, double gain = 1.0,
    bool centerDC = true);

bool fftGenerateLaplacianUnsharpFilter(cv::OutputArray dst, const cv::Size & fftSize, double gain = 1.0,
    double bwrc = 1, int bworder = 4,
    bool centerDC = true);

// Space Isotropic Gaussian-Based unsharp mask
bool fftGenerateGaussianUnsharpFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double sigma_space, double gain, bool centerDC = true);

// Space Isotropic Butterworth-Based unsharp mask filter
// Butterworth's formula: 1.0 / (1.0 + (r / rc)^(n))
bool fftGenerateButterworthUnsharpFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double rc, double order, double gain, bool centerDC = true);

// Discrete Laplacian Filter for Periodic+Smooth Decomposition
bool fftGenerateDiscreteLaplacianFilter(cv::OutputArray dst, const cv::Size & fftSize,
    bool centerDC = true);

/**
 * @brief Generate 2D Tukey apodization window.
 * @param alpha Window shape parameter in the range [0.0, 1.0].
 * @return cv::Mat1f Matrix of type CV_32FC1 with window coefficients ranging from 0.0 to 1.0.
**/
void fftCreateTukeyApodizationWindow(cv::OutputArray _dst, const cv::Size& targetFrameSize, double alpha);
void fftCreateSuperEllipticalApodizationWindow(cv::OutputArray _dst, const cv::Size & size, double edgeSize);
void fftCreateEllipticalApodizationWindow(cv::OutputArray _dst, const cv::Size & size, double edgeSize);

/**
 * @brief Generates an inverse frequency-domain cross-shaped filter to suppress rectangular window artifacts.
 *
 * This function constructs a 2D weighting matrix in the frequency domain designed to mitigate
 * spectral leakage ("cross-shaped" or "ray" artifacts) caused by the rectangular boundaries
 * of the input ROI (Region of Interest) during FFT-based cross- or phase correlation.
 * It models the vertical and horizontal leakage profiles and applies Tikhonov regularization
 * to invert the artifact field safely without noise amplification.
 *
 * @param[in]  fftSize   The size of the FFT grid (total dimensions of the spectrum matrix).
 * @param[in]  rectSize  The dimensions of the source rectangular window/ROI causing the leakage.
 * @param[out] dst       Output 2D single-channel matrix (`CV_32FC1`) containing the generated filter.
 * @param[in]  _csigma   Characteristic scale factor controlling the width/decay of the artifact rays.
 * @param[in]  _calpha   Tikhonov regularization parameter. Controls the stability of the inversion
 *                       near the high-amplitude artifact zones (prevents division by zero).
 * @param[in]  centerDC  If true, the DC component (zero frequency) is assumed to be in the center
 *                       of the matrix (shifted FFT). If false, DC is at (0,0).
 *
 * @note Implements multi-threaded generation using `parallel_for` for optimal performance.
 */
void fftGenerateInverseCrossFilter(const cv::Size & fftSize, const cv::Size & rectSize, cv::OutputArray dst,
    double _csigma = 0.5, double _calpha = 0.01, bool centerDC = false);

// Space-to-Frequency Drizzle Stack Transfer Filter:
// H(f) = sinc(drizzle_scale * f) * sinc(drop_size * drizzle_scale * f) * sinc(f)
// where f is frequency in cycles per output (accumulator) pixel.
bool fftGenerateDrizzleFilter(cv::OutputArray dst, const cv::Size & fftSize,
    double drizzle_scale, double drop_size, bool includeSrcAperture, bool includeAccAperture,
    double gain, bool inverse,
    bool centerDC);

/**
* @brief DFT with Virginie Moizan decomposition into periodic and smooth components (Periodic + Smooth) in Complex CV_32FC2 format.
* Combines boundary edges V-spectrum generation, Laplacian filtering (S), and subtraction (P).
* The Inverse Discrete Laplacian Filter VLAP must be prepared before this call with centerDC=false.
*   const cv::Mat1f VLAP = fftGenerateDiscreteLaplacianFilter(fftSize, false);
*  The target fftSize (FFT padding) is defined by the VLAP.size()
*
* @param[in]  _src          Input single-channel real image (CV_32FC1).
* @param[in]  VLAP          Inverse Laplace filter (size M x N, type CV_32FC1, DC at top-left corner).
* @param[out] P_SPECTRUM    Output Complex spectrum of the PERIODIC component (size M x N, type CV_32FC2).
* @param[out] S_SPECTRUM    Output Complex spectrum of the SMOOTH component (size M x N, type CV_32FC2).
* @param[out] V_SPECTRUM    Optional Output Complex spectrum of the SMOOTH component (size M x N, type CV_32FC2).
**/
bool fftPPSDecomposition(cv::InputArray src_image, const cv::Mat1f & VLAP,
    cv::OutputArray P_SPECTRUM, cv::OutputArray S_SPECTRUM,
    cv::OutputArray V_SPECTRUM = cv::noArray());

bool fftPPSDecomposition(cv::InputArray src_image, const cv::Mat1f & VLAP,
    std::vector<cv::Mat2f> * P_SPECTRUMS, std::vector<cv::Mat2f> * S_SPECTRUMS);

bool fftPPSDecompositionPlanes(const std::vector<cv::Mat> & planes, const cv::Mat1f & VLAP,
    std::vector<cv::Mat2f> * P_SPECTRUMS, std::vector<cv::Mat2f> * S_SPECTRUMS,
    std::vector<cv::Mat2f> * V_SPECTRUMS = nullptr);

/**
* @brief DFT with Virginie Moizan decomposition into periodic and smooth components (Periodic + Smooth) in OpenCV CCS format.
* Combines boundary edges V-spectrum generation, Laplacian filtering (S), and subtraction (P) into a single pass.
* The Inverse Discrete Laplacian Filter VLAP must be prepared before this call with centerDC=false.
*   const cv::Mat1f VLAP = fftGenerateDiscreteLaplacianFilter(fftSize, false);
*  The target fftSize (FFT padding) is defined by the VLAP.size()
*
* @param[in]  _src          Input single-channel real image (CV_32FC1).
* @param[in]  VLAP          Inverse Laplace filter (size M x N, type CV_32FC1, DC at top-left corner).
* @param[out] P_SPECTRUM    Output CCS spectrum of the PERIODIC component (size M x N, type CV_32FC1).
* @param[out] S_SPECTRUM    Output CCS spectrum of the SMOOTH component (size M x N, type CV_32FC1).
**/
bool fftPPSDecompositionCCS(cv::InputArray _src, const cv::Mat1f & VLAP,
    cv::OutputArray P_SPECTRUM, cv::OutputArray S_SPECTRUM);

bool fftPPSDecompositionCCSPlanes(const std::vector<cv::Mat> & planes, const cv::Mat1f & VLAP,
    std::vector<cv::Mat1f> & P_SPECTRUMS, std::vector<cv::Mat1f> & S_SPECTRUMS);

/**
 * Analytical computation of the 2D Complex CV_32FC2 boundary edges spectrum V via 1D DFT of rows and columns.
 * Implements Virginie Moizan decomposition directly into fft domain avoiding extra call to cv::dft().
 * The src must be singke-channel real image
 *
 * The classic way to get the same output is to use the cv::dft():
 *   cv::Mat V;
 *   fftCreateVMatrix(SRC, V);
 *   cv::dft(V, V_SPECTRUM, cv::DFT_COMPLEX_OUTPUT);
 */
bool fftComputeVSpectrumComplex(cv::InputArray _src,
    cv::OutputArray _complexSpectrum);

/*
 * Create boundary edges V-Matrix for Periodic+Smooth Decomposition
 * */
void fftCreateVMatrix(cv::InputArray _src, cv::OutputArray _dst);

/**
 * CV_32FC1 CCS input -> CV_32FC2 Complex output
 * */
bool fftUnpackCCSSpectrum(cv::InputArray ccsSpectrum,
    cv::OutputArray _complexSpectrum,
    bool centerDC);

/**
 * CV_32FC1 CCS input -> CV_32FC2 Complex output with sign alternating
 * */
bool fftUnpackCCSSpectrumAlternateSign(cv::InputArray _ccsSpectrum,
    cv::OutputArray _complexSpectrum);

/**
 * CV_32FC2 Complex input -> CV_32FC1 CCS packed output
 * Pack full complex spectrum of the signal into OpenCV CCS format.
 **/
bool fftPackCCSSpectrum(cv::InputArray _complexSpectrum,
    cv::OutputArray _ccsSpectrum);


/**
* @brief Performs element-wise multiplication of a complex spectrum by a general-purpose real filter
* @param[in] inputComplexSpectrum Input complex spectrum (size M x N, type CV_32FC2).
* @param[in] filter Real filter (size M x N, type CV_32FC1). Each pixel corresponds to a frequency.
* @param[out] outputComplexSpectrum Output spectrum resulting from the multiplication, in CV_32FC2 complex format.
*/
bool fftMulSpectrum(cv::InputArray inputComplexSpectrum, const cv::Mat1f & filter,
    cv::OutputArray outputComplexSpectrum);

/**
* @brief Performs element-wise multiplication of a CCS packed spectrum by a general-purpose real filter
* @param[in] ccsSpectrum Input spectrum in OpenCV CCS format (size M x N, type CV_32FC1).
* @param[in] filter Real filter (size M x N, type CV_32FC1). Each pixel corresponds to a frequency.
* @param[out] ccsOutputSpectrum Output spectrum resulting from the multiplication, in OpenCV CCS format.
*/
bool fftMulSpectrumCCS(cv::InputArray ccsSpectrum, const cv::Mat1f & filter,
    cv::OutputArray ccsOutputSpectrum);

/**
 * @brief Weighted cross correlation of two spectrums packed in OpenCV CCS format.
 *   Because of CCS is packed format the both vertical and horizontal sizes of spectrums
 *   must be even if filter embeds alternating sign, otherwise incorrect complex conjugation
 *   may happen because the filter becomes not symmetrical.
*/
double fftCrossSpectrumWeightedCCS(cv::InputArray _ccsSpectrum1, cv::InputArray _ccsSpectrum2,
    const cv::Mat1f & filter, cv::OutputArray _crossSpectrum);

/** Lets keep it here mainly for debug purposes */
double fftCrossSpectrumWeightedCmplx(const cv::Mat2f & cmplxSpectrum1,const cv::Mat2f & cmplxSpectrum2,
    const cv::Mat1f & filter, cv::OutputArray _crossSpectrum);


/**
 * @brief Computes the weighted phase correlation cross of two spectra packed in OpenCV CCS format.
 *   Because of CCS is packed format the both vertical and horizontal sizes of spectrums
 *   must be even if filter embeds alternating sign, otherwise incorrect complex conjugation
 *   may happen because the filter becomes not symmetrical.
 *
 *   IN-PLACE Computation is NOT supported, result may be undefined.
 *
 * This function performs element-wise cross-multiplication of two spectra with conjugation of the
 * second spectrum, followed by phase whitening (amplitude normalization) and application of a real bandpass filter.
 * Mathematically, for each frequency it computes: \f$ DST = filter \cdot \frac{S_1 \cdot S_2^*}{|S_1 \cdot S_2^*|} \f$
 *
 * @note The algorithm is optimized for multi-threaded execution (via parallel_for) and operates directly
 * on the packed OpenCV CCS (Complex Conjugate Symmetrical) format. This eliminates redundant memory
 * allocations for full complex matrices.
 *
 * @note **Normalization & Correlation Peak Mechanics:**
 * If the input `filter` is pre-normalized using the L1-norm to unity (i.e., sum(gw) = 1), then the subsequent
 * call to inverse Fourier transform `cv::idft(..., cv::DFT_REAL_OUTPUT)` WITHOUT the `cv::DFT_SCALE` flag
 * will yield a peak value of strictly **1.0** on the autocorrelation map (given a perfect match). This occurs
 * because the \f$1/N\f$ scale introduced by the filter's L1-normalization perfectly cancels out the internal \f$N\f$
 * scaling factor inherent to OpenCV's unscaled IDFT.
 *
 * @param[in] ccsSpectrum1 First input image spectrum in OpenCV CCS format (CV_32FC1, real matrix).
 * @param[in] ccsSpectrum2 Second input image spectrum in OpenCV CCS format (CV_32FC1, real matrix).
 * @param[in] filter Real bandpass filter matrix (frequency weights) matching the size of the input spectra.
 * @param[out] _crossSpectrum Output filtered cross-spectrum in CCS format (CV_32FC1).
 *
 * @return Returns false in case of a size mismatch error.
 */
bool fftPhaseCorrelateWeightedCCS(cv::InputArray _ccsSpectrum1, cv::InputArray _ccsSpectrum2,
    const cv::Mat1f & filter, cv::OutputArray _crossSpectrum);


/**
 * @brief Computes the bandpass-filtered autocorrelation spectrum (energy map) in CCS format.
 *
 * This function performs an in-place-like multiplication of a complex CCS spectrum by a real-valued
 * amplitude filter. It automatically handles the internal layout symmetry of the OpenCV CCS format
 * and eliminates the imaginary components, as the autocorrelation of a real signal is strictly real.
 *
 * @param[in] ccsSpectrum Input spectrum matrix of type CV_32FC1, packed in OpenCV's CCS
 *                        (Complex Conjugate Symmetric) format (e.g., generated by cv::dft with DFT_REAL_OUTPUT).
 *
 * @param[in] filter Precomputed amplitude filter matrix of type CV_32FC1 and of the EXACT SAME SIZE
 *                   as ccsSpectrum.
 *                   CRITICAL LAYOUT REQUIREMENTS:
 *                   - Must be in NORMAL UNPACKED 2D FFT layout (NOT a CCS matrix).
 *                   - Contains only the REAL PLANE (magnitude/amplitude weights).
 *                   - DC component (zero frequency) must be located strictly at the top-left pixel (0,0).
 *                   - High frequencies (Nyquist) must converge toward the center of the matrix (rows/2, cols/2).
 *                   - All 4 quadrants must be explicitly present and symmetric relative to the Nyquist axes.
 *                   - To bake in an embedded fftShift, multiply the filter values by the alternating
 *                     sign mask beforehand during its generation.
 *
 * @param[out] _autoCrossSpectrum Output filtered autocorrelation spectrum matrix of type CV_32FC1
 *                                in CCS format.
 *
 * @return double The total integrated bandpass energy of the filtered spectrum,
 */
double fftAutoCrossSpectrumWeightedCCS(cv::InputArray ccsSpectrum, const cv::Mat1f & filter,
    cv::OutputArray _autoCrossSpectrum);


/**
* @brief Function for automatically determining the position angle from the FFT spectrum module
* @param fftSpectrum Cleaned FFT spectrum (after ppsDecomposition and morphological smoothing)
* @return double Polar axis position angle in degrees [0, 180)
*/
double fftEstimateRadonOrientation(const cv::Mat1f & fftSpectrum,
    cv::OutputArray outputDebugHistogram = cv::noArray());



/**
 * @brief Computes 2D Phase Coherence map C(w) = Re(S1 * conj(S2)) / (|S1| * |S2|)
 *        between two complex spectra (CV_32FC2).
 *        Output values are in [-1.0, +1.0] (CV_32FC1).
 */
bool fftPhaseCoherence2D(cv::InputArray _cmplxSpectrum1, cv::InputArray _cmplxSpectrum2,
    cv::OutputArray _dst, bool centerDC);

/**
 * @brief Single-pass 2D Phase Coherence map C(w) = Re(S1 * conj(S2)) / (|S1| * |S2|)
 *        directly from two OpenCV CCS packed spectra (CV_32FC1).
 *        Output values are in [-1.0, +1.0] (CV_32FC1).
 */
bool fftPhaseCoherence2DCCS(cv::InputArray _ccsSpectrum1, cv::InputArray _ccsSpectrum2,
    cv::OutputArray _dst, bool centerDC);

/**
 * @brief Radial Fourier Shell/Ring Correlation (FSC) profile for packed OpenCV CCS spectra:
 *        FSC(r) = sum_r Re(S1 * conj(S2)) / sqrt(sum_r |S1|^2 * sum_r |S2|^2)
 *        Dimensionless radius: 0.0 at DC, 1.0 at frame edges, sqrt(2) at corners.
 */
bool fftRadialFSCCCS(const cv::Mat1f & ccsSpectrum1, const cv::Mat1f & ccsSpectrum2,
    cv::Mat1f & outputProfile);


bool fftInverseFilter(cv::InputArray _src, cv::OutputArray _dst,
    double gain, bool wiener = false);

#endif /* __fft_h__ */
