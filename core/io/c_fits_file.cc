/*
 * c_fits_file.cc
 *
 *  Created on: Jan 9, 2021
 *      Author: amyznikov
 *
 *  TODO: https://root.cern/doc/v610/TFITS_8cxx_source.html
 */

#include "c_fits_file.h"

#if HAVE_CFITSIO

#include <core/proc/run-loop.h>
#include <core/ssprintf.h>
#include <core/debug.h>

#ifdef _WIN32
#  include <shlwapi.h>
#  define strcasestr StrStrIA  // StrStrIA - link with -lshlwapi
#else
#  ifndef _GNU_SOURCE
#    define _GNU_SOURCE // for strcasestr
#  endif
#  include <string.h>
#endif

static constexpr size_t FITS_STREAMING_THRESHOLD_BYTES = 16 * 1024 * 1024;

static const char * fits_errmsg(int status)
{
  static thread_local char errmsg[128];
  fits_get_errstatus(status, errmsg);
  return errmsg;
}

static int bitpix2bpp(int bitpix)
{
  switch ( bitpix ) {
    case BYTE_IMG:
    case SBYTE_IMG:  return 8;
    case SHORT_IMG:
    case USHORT_IMG: return 16;
    case LONG_IMG:
    case ULONG_IMG:  return 32;
    case FLOAT_IMG:  return -32;
    case DOUBLE_IMG: return -64;
    default:         return 0;
  }
}

static int bitpix2ddepth(int bitpix)
{
  switch ( bitpix ) {
  case BYTE_IMG :  // 8
    return CV_8U;
  case SBYTE_IMG :  //    10
    return CV_8S;
  case SHORT_IMG :  //    16
    return CV_16S;
  case USHORT_IMG :  //    20
    return CV_16U;
  case LONG_IMG :  //    32
    return CV_32S;
  case ULONG_IMG :  //    40
    return CV_32S;
  case FLOAT_IMG :  //  -32
    return CV_32F;
  case DOUBLE_IMG :  //  -64
    return CV_64F;

    // case LONGLONG_IMG :  // 64
    // case ULONGLONG_IMG :  //    80
  default :
    break;
  }

  return -1;
}

static bool cvdepth2fits(int depth, int * bitpix, int * datatype)
{
  switch (depth) {
    case CV_8U:
      *bitpix = BYTE_IMG;
      *datatype = TBYTE;
      break;
    case CV_8S:
      *bitpix = SHORT_IMG;
      *datatype = TSBYTE;
      break;
    case CV_16U:
      *bitpix = USHORT_IMG;
      *datatype = TUSHORT;
      break; // cfitsio will automatically add BZERO=32768
    case CV_16S:
      *bitpix = SHORT_IMG;
      *datatype = TSHORT;
      break;
    case CV_32S:
      *bitpix = LONG_IMG;
      *datatype = TINT;
      break;
    case CV_32F:
      *bitpix = FLOAT_IMG;
      *datatype = TFLOAT;
      break;
    case CV_64F:
      *bitpix = DOUBLE_IMG;
      *datatype = TDOUBLE;
      break;
    default:
      return false;
  }

  return true;
}

static inline int cvdepth2datatype(int depth)
{
  int bitpix = -1, datatype = -1;
  cvdepth2fits(depth, &bitpix, &datatype);
  return datatype;
}

static bool read_fits_plane(fitsfile * fp, int datatype, int plane_idx, cv::Mat & dst, int & status)
{
  const int w = dst.cols;
  const int h = dst.rows;
  long fpixel[3] = { 1, 1, plane_idx };
  int anynul = 0;

  if ( dst.isContinuous() ) {
    const long nelements = static_cast<long>(w) * h;
    return fits_read_pix(fp, datatype, fpixel, nelements, nullptr, dst.data, &anynul, &status) == 0;
  }

  for ( int y = 0; y < h; ++y ) {
    *(fpixel + 0) = 1;
    *(fpixel + 1) = y + 1;
    if ( fits_read_pix(fp, datatype, fpixel, w, nullptr, dst.ptr(y), &anynul, &status) ) {
      return false;
    }
  }
  return true;
}

static bool write_fits_plane(fitsfile * fp, int datatype, int plane_idx, const cv::Mat & src, int & status)
{
  const int w = src.cols;
  const int h = src.rows;
  long fpixel[3] = { 1, 1, plane_idx };

  if ( src.isContinuous() ) {
    const long nelements = static_cast<long>(w) * h;
    return fits_write_pix(fp, datatype, fpixel, nelements, const_cast<uint8_t*>(src.data), &status) == 0;
  }

  for ( int y = 0; y < h; ++y ) {
    *(fpixel + 0) = 1;
    *(fpixel + 1) = y + 1;
    if ( fits_write_pix(fp, datatype, fpixel, w, const_cast<uint8_t*>(src.ptr(y)), &status) ) {
      return false;
    }
  }
  return true;
}

template <typename T>
static void scatter_row_to_interleaved(const T * src_row, T * dst_row, int width, int channels, int target_ch)
{
  for ( int x = 0; x < width; ++x ) {
    dst_row[x * channels + target_ch] = src_row[x];
  }
}

static bool read_fits_plane_interleaved(fitsfile * fp, int datatype, int plane_idx, cv::Mat & dst, int target_ch, int & status)
{
  const int w = dst.cols;
  const int h = dst.rows;
  const int cn = dst.channels();
  const size_t elem_size = dst.elemSize1();
  long fpixel[3] = { 1, 1, plane_idx };
  int anynul = 0;

  // Buffer for one row
  std::vector<uint8_t> row_buf(w * elem_size);

  for ( int y = 0; y < h; ++y ) {
    fpixel[0] = 1;
    fpixel[1] = y + 1;

    if ( fits_read_pix(fp, datatype, fpixel, w, nullptr, row_buf.data(), &anynul, &status) ) {
      return false;
    }

    uint8_t * dst_ptr = dst.ptr(y);
    switch ( dst.depth() ) {
      case CV_8U:  scatter_row_to_interleaved(reinterpret_cast<const uint8_t*>(row_buf.data()),  reinterpret_cast<uint8_t*>(dst_ptr),  w, cn, target_ch); break;
      case CV_8S:  scatter_row_to_interleaved(reinterpret_cast<const int8_t*>(row_buf.data()),   reinterpret_cast<int8_t*>(dst_ptr),   w, cn, target_ch); break;
      case CV_16U: scatter_row_to_interleaved(reinterpret_cast<const uint16_t*>(row_buf.data()), reinterpret_cast<uint16_t*>(dst_ptr), w, cn, target_ch); break;
      case CV_16S: scatter_row_to_interleaved(reinterpret_cast<const int16_t*>(row_buf.data()),  reinterpret_cast<int16_t*>(dst_ptr),  w, cn, target_ch); break;
      case CV_32S: scatter_row_to_interleaved(reinterpret_cast<const int32_t*>(row_buf.data()),  reinterpret_cast<int32_t*>(dst_ptr),  w, cn, target_ch); break;
      case CV_32F: scatter_row_to_interleaved(reinterpret_cast<const float*>(row_buf.data()),    reinterpret_cast<float*>(dst_ptr),    w, cn, target_ch); break;
      case CV_64F: scatter_row_to_interleaved(reinterpret_cast<const double*>(row_buf.data()),   reinterpret_cast<double*>(dst_ptr),   w, cn, target_ch); break;
      default: return false;
    }
  }

  return true;
}

template <typename T>
static void gather_row_from_interleaved(const T * src_row, T * dst_row, int width, int channels, int src_ch)
{
  for ( int x = 0; x < width; ++x ) {
    *(dst_row + x) = *(src_row + x * channels + src_ch);
  }
}

static bool write_fits_plane_interleaved(fitsfile * fp, int datatype, int plane_idx, const cv::Mat & src, int src_ch, int & status)
{
  const int w = src.cols, h = src.rows, cn = src.channels();
  long fpixel[] = { 1, 1, plane_idx };
  std::vector<uint8_t> row_buf(w * src.elemSize1());

  for ( int y = 0; y < h; ++y ) {
    *(fpixel + 0) = 1;
    *(fpixel + 1) = y + 1;
    const uint8_t * src_ptr = src.ptr(y);
    switch ( src.depth() ) {
      case CV_8U:  gather_row_from_interleaved(reinterpret_cast<const uint8_t*>(src_ptr),  reinterpret_cast<uint8_t*>(row_buf.data()),  w, cn, src_ch); break;
      case CV_8S:  gather_row_from_interleaved(reinterpret_cast<const int8_t*>(src_ptr),   reinterpret_cast<int8_t*>(row_buf.data()),   w, cn, src_ch); break;
      case CV_16U: gather_row_from_interleaved(reinterpret_cast<const uint16_t*>(src_ptr), reinterpret_cast<uint16_t*>(row_buf.data()), w, cn, src_ch); break;
      case CV_16S: gather_row_from_interleaved(reinterpret_cast<const int16_t*>(src_ptr),  reinterpret_cast<int16_t*>(row_buf.data()),  w, cn, src_ch); break;
      case CV_32S: gather_row_from_interleaved(reinterpret_cast<const int32_t*>(src_ptr),  reinterpret_cast<int32_t*>(row_buf.data()),  w, cn, src_ch); break;
      case CV_32F: gather_row_from_interleaved(reinterpret_cast<const float*>(src_ptr),    reinterpret_cast<float*>(row_buf.data()),    w, cn, src_ch); break;
      case CV_64F: gather_row_from_interleaved(reinterpret_cast<const double*>(src_ptr),   reinterpret_cast<double*>(row_buf.data()),   w, cn, src_ch); break;
      default: return false;
    }
    if ( fits_write_pix(fp, datatype, fpixel, w, row_buf.data(), &status) ) {
      return false;
    }
  }
  return true;
}

static bool read_fits_mat(fitsfile * fp, int datatype, cv::Mat & dst, enum COLORID colorid, int & status)
{
  const int cn = dst.channels();

  if ( cn == 1 ) {
    return read_fits_plane(fp, datatype, 1, dst, status);
  }

  if ( (dst.total() * dst.elemSize()) >= FITS_STREAMING_THRESHOLD_BYTES ) {
    for ( int i = 0; i < cn; ++i ) {
      const int target_idx = (cn == 3 && colorid == COLORID_BGR) ? (2 - i) : i;
      if ( !read_fits_plane_interleaved(fp, datatype, i + 1, dst, target_idx, status) ) {
        return false;
      }
    }
  }
  else {
    std::vector<cv::Mat> planes(cn);
    for ( int i = 0; i < cn; ++i ) {
      planes[i].create(dst.size(), CV_MAKETYPE(dst.depth(), 1));
      const int target_idx = (cn == 3 && colorid == COLORID_BGR) ? (2 - i) : i;
      if ( !read_fits_plane(fp, datatype, i + 1, planes[target_idx], status) ) {
        return false;
      }
    }
    cv::merge(planes, dst);
  }

  return true;
}

static bool write_fits_mat(fitsfile * fp, int datatype, const cv::Mat & src, enum COLORID colorid, int & status)
{
  const int cn = src.channels();

  if ( cn == 1 ) {
    return write_fits_plane(fp, datatype, 1, src, status);
  }

  if ( (src.total() * src.elemSize()) >= FITS_STREAMING_THRESHOLD_BYTES ) {
    for ( int i = 0; i < cn; ++i ) {
      const int src_idx = (cn == 3 && colorid == COLORID_BGR) ? (2 - i) : i;
      if ( !write_fits_plane_interleaved(fp, datatype, i + 1, src, src_idx, status) ) {
        return false;
      }
    }
  }
  else {
    std::vector<cv::Mat> planes;
    cv::split(src, planes);
    for ( int i = 0; i < cn; ++i ) {
      const int src_idx = (cn == 3 && colorid == COLORID_BGR) ? (2 - i) : i;
      if ( !write_fits_plane(fp, datatype, i + 1, planes[src_idx], status) ) {
        return false;
      }
    }
  }

  return true;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

/** @brief default d'tor closes fits file if was opened */
c_fits_file::~c_fits_file()
{
  close();
}

/** @brief return cfitsio status code of last operation */
int c_fits_file::status() const
{
  return _status;
}

/** @brief return cfitsio error message associated with status code of last operation */
const char * c_fits_file::statusmsg() const
{
  return fits_errmsg(_status);
}

/** @brief close fits file */
void c_fits_file::close()
{
  if ( fp ) {
    int status = 0; /* don't alter this->status_ value */
    fits_close_file(fp, &status);
    fp = nullptr;
  }
}

/** @brief Read-Only access to fits header row by row */
const std::vector<c_fits_file::FKEY> & c_fits_file::header() const
{
  return _header;
}

/** @brief total number of HDUs in fits file */
int c_fits_file::num_hdus() const
{
  return _num_hdus;
}

/** @brief bits per pixels, don't miss with internal cfitsio _bitpix */
int c_fits_file::bpp() const
{
  return _bpp;
}

/** @brief current bitpix of loaded data */
int c_fits_file::bitpix() const
{
  return _bitpix;
}

/** @brief suggested cv::Mat depth for current bitpix of loaded data  */
int c_fits_file::ddepth() const
{
  return bitpix2ddepth(_bitpix);
}

/** @brief suggested cv::Mat channels count for current naxes */
int c_fits_file::channels() const
{
  if ( _naxes.size() == 3 && _naxes[2] == 3 ) {
    return 3;
  }
  if ( _naxes.size() == 2 ) {
    return 1;
  }

  /* not supported combination */
  return 0;
}

/** @brief return colorid for current image */
enum COLORID c_fits_file::colorid() const
{
  return _colorid;
}

/** @brief suggested cv::Mat size for current naxes */
cv::Size c_fits_file::size() const
{
  if ( _naxes.size() >= 2 ) {
    return cv::Size(_naxes[0], _naxes[1]);
  }
  return cv::Size(-1, -1);
}


/** @brief number of dimensions of the image */
int c_fits_file::naxis() const
{
  return _naxes.size();
}

/** @brief current bzero of loaded data  */
double c_fits_file::bzero() const
{
  return _bzero;
}

/** @brief size of each dimension */
const std::vector<long> & c_fits_file::naxes() const
{
  return _naxes;
}

/** @brief size of image dimension specified by index */
long c_fits_file::naxes(int index) const
{
  return _naxes[index];
}

const char* c_fits_file::colorid2fits(enum COLORID colorid)
{
  switch (colorid) {
    case COLORID_BAYER_RGGB:
      return "RGGB";
    case COLORID_BAYER_GRBG:
      return "GRBG";
    case COLORID_BAYER_GBRG:
      return "GBRG";
    case COLORID_BAYER_BGGR:
      return "BGGR";
    case COLORID_BAYER_CYYM:
      return "CYYM";
    case COLORID_BAYER_YCMY:
      return "YCMY";
    case COLORID_BAYER_YMCY:
      return "YMCY";
    case COLORID_BAYER_MYYC:
      return "MYYC";

    case COLORID_MONO:
      return "MONO";
    case COLORID_RGB:
      return "RGB";
    case COLORID_BGR:
      return "BGR";
    case COLORID_BGRA:
      return "BGRA";

    case COLORID_OPTFLOW:
      return "OPTFLOW";

    default:
      break;
  }

  return nullptr;
}

enum COLORID c_fits_file::fits2colorid(const char * cname)
{
  if ( cname && *cname ) {

    // Trim leading spaces/quotes
    while ( *cname == ' ' || *cname == '\t' || *cname == '\'' ) {
      ++cname;
    }

    // Find length without trailing spaces/quotes
    size_t len = strlen(cname);
    while ( len > 0 && (cname[len - 1] == ' ' || cname[len - 1] == '\t' || cname[len - 1] == '\'') ) {
      --len;
    }

    if ( len > 0 ) {
      constexpr static struct S {
        const char * pattern;
        enum COLORID colorid;
      } known_colorids[] = {
          { "RGGB", COLORID_BAYER_RGGB },
          { "GRBG", COLORID_BAYER_GRBG },
          { "GBRG", COLORID_BAYER_GBRG },
          { "BGGR", COLORID_BAYER_BGGR },
          { "CYYM", COLORID_BAYER_CYYM },
          { "YCMY", COLORID_BAYER_YCMY },
          { "YMCY", COLORID_BAYER_YMCY },
          { "MYYC", COLORID_BAYER_MYYC },

          { "MONO", COLORID_MONO },
          { "GRAY", COLORID_MONO },
          { "GREY", COLORID_MONO },
          { "RAW", COLORID_MONO },
          { "RGB", COLORID_RGB },
          { "BGR", COLORID_BGR },
          { "BGRA", COLORID_BGRA },

          { "OPTFLOW", COLORID_OPTFLOW },
      };

      for ( uint i = 0; i < sizeof(known_colorids) / sizeof(known_colorids[0]); ++i ) {
        if ( strlen(known_colorids[i].pattern) == len &&
             strncasecmp(cname, known_colorids[i].pattern, len) == 0 ) {
          return known_colorids[i].colorid;
        }
      }
    }
  }

  return COLORID_UNKNOWN;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

c_fits_reader::c_fits_reader(const std::string & filename)
{
  open(filename);
}


bool c_fits_reader::is_open() const
{
  return fp != nullptr;
}

bool c_fits_reader::open(const std::string & filename)
{
  int numkeys = 0;
  int naxis = 0;
  int bitdepth = 0;
  char bayerpat[FLEN_VALUE] = "";
  char colortyp[FLEN_VALUE] = "";

  close();

  _header.clear();
  _naxes.clear();
  _num_hdus = 0;
  _bpp = 0;
  _bitpix = 0;
  _bzero = 0.0;
  _colorid = COLORID_UNKNOWN;
  _row_order = ROWORDER_BOTTOM_UP;

  fits_open_diskfile(&fp, filename.c_str(), READONLY, &(_status = 0));
  if ( !fp || _status ) {
    CF_ERROR("'%s': fits_open_file() fails: %s", filename.c_str(), fits_errmsg(_status));
    return false;
  }

  /*
   * Read FITS header row by row
   */
  if ( fits_get_hdrspace(fp, &numkeys, nullptr, &(_status = 0)) ) {
    CF_ERROR("'%s': fits_get_hdrspace() fails: %s", filename.c_str(), fits_errmsg(_status));
    goto end;
  }

  _header.reserve(numkeys);

  for ( int keynum = 1; keynum <= numkeys; ++keynum ) {
    FKEY c;
    char keyname[256] = "";
    char value[256] = "";
    char comment[256] = "";

    if ( fits_read_keyn(fp, keynum, keyname, value, comment, &(_status = 0)) ) {
      CF_ERROR("'%s': fits_read_keyn(keynum=%d) fails: %s", filename.c_str(), keynum, fits_errmsg(_status));
      goto end;
    }

    c.name = keyname;
    c.value = value;
    c.comment = comment;
    _header.emplace_back(c);

    if ( strcasecmp(keyname, "ROWORDER") == 0 ) {
      if ( strcasestr(value, "TOP-DOWN") != nullptr ) {
        _row_order = ROWORDER_TOP_DOWN;
      }
      else if ( strcasestr(value, "BOTTOM-UP") != nullptr ) {
        _row_order = ROWORDER_BOTTOM_UP;
      }
      else {
        CF_WARNING("Unrecognized 'ROWORDER' value: '%s'. Using BOTTOM-UP by default", value);
      }
    }
  }

  if ( fits_get_num_hdus(fp, &_num_hdus, &(_status = 0)) ) {
    CF_ERROR("'%s': fits_get_num_hdus() fails: %s", filename.c_str(), fits_errmsg(_status));
    goto end;
  }

  /*
   * Determine storage format (_bitpix) and effective sensor bit depth (_bpp)
   */
  if ( fits_get_img_type(fp, &_bitpix, &(_status = 0)) ) {
    CF_ERROR("'%s': fits_get_img_type() fails: %s", filename.c_str(), fits_errmsg(_status));
    goto end;
  }

  if ( fits_read_key(fp, TDOUBLE, "BZERO", &_bzero, nullptr, &(_status = 0)) ) {
    if ( _status == KEY_NO_EXIST ) {
      _status = 0;
      _bzero = 0.0;
    }
    else {
      CF_ERROR("'%s': fits_read_key(BZERO) fails: %s", filename.c_str(), fits_errmsg(_status));
      goto end;
    }
  }
  else if ( _bitpix == SHORT_IMG && _bzero == 32768.0 ) {
    _bitpix = USHORT_IMG;
  }
  else if ( _bitpix == LONG_IMG && _bzero == 2147483648.0 ) {
    _bitpix = ULONG_IMG;
  }

  // Try to read explicit sensor/ADC bit depth (e.g. 10, 12, 14 for 16-bit container)
  fits_read_key(fp, TINT, "BITDEPTH", &bitdepth, nullptr, &(_status = 0));
  if ( _status == KEY_NO_EXIST ) {
    _status = 0;
    bitdepth = 0;
  }
  else if ( _status != 0 ) {
    CF_ERROR("'%s': fits_read_key(BITDEPTH) fails: %s", filename.c_str(), fits_errmsg(_status));
    goto end;
  }

  _bpp = (bitdepth > 0) ? bitdepth : bitpix2bpp(_bitpix);

  /*
   * Get image dimensions
   */
  if ( fits_get_img_dim(fp, &naxis, &(_status = 0)) ) {
    CF_ERROR("'%s': fits_get_img_dim() fails: %s", filename.c_str(), fits_errmsg(_status));
    goto end;
  }

  _naxes.resize(naxis, 0);
  if ( fits_get_img_size(fp, naxis, _naxes.data(), &(_status = 0)) ) {
    CF_ERROR("'%s': fits_get_img_size() fails: %s", filename.c_str(), fits_errmsg(_status));
    goto end;
  }

  if ( _naxes.size() < 2 || _naxes.size() > 3 ) {
    CF_ERROR("'%s': Unsupported FITS image with naxes=%zu", filename.c_str(), _naxes.size());
    _status = BAD_NAXIS;
    goto end;
  }

  /*
   * Determine COLORID
   */
  if ( _naxes.size() == 2 ) {
    fits_read_key(fp, TSTRING, "BAYERPAT", bayerpat, nullptr, &(_status = 0));
    if ( _status == KEY_NO_EXIST ) {
      _status = 0;
    }
  }

  fits_read_key(fp, TSTRING, "COLORTYP", colortyp, nullptr, &(_status = 0));
  if ( _status == KEY_NO_EXIST ) {
    _status = 0;
  }

  if ( *bayerpat ) {
    _colorid = fits2colorid(bayerpat);
  }
  else if ( *colortyp ) {
    _colorid = fits2colorid(colortyp);
  }

  CF_DEBUG("COLORTYP='%s' bayerpat='%s' _colorid=%d(%s)", colortyp, bayerpat, (int)_colorid, toCString(_colorid));

  // consistency check for _colorid and channels()
  if ( true ) {
    const int cn = channels();
    if ( cn == 1 ) {
      if ( _colorid == COLORID_UNKNOWN || _colorid == COLORID_RGB || _colorid == COLORID_BGR || _colorid == COLORID_BGRA ) {
        _colorid = COLORID_MONO;
      }
    }
    else if ( cn == 3 ) {
      if ( _colorid != COLORID_RGB && _colorid != COLORID_BGR ) {
        _colorid = COLORID_BGR;
      }
    }
  }

end:
  if ( _status ) {
    close();
  }

  return _status == 0;
}

bool c_fits_reader::read(cv::OutputArray outImage, int ddepth, cv::OutputArray outWeights)
{
  if ( !is_open() ) {
    return false;
  }

  if ( outImage.fixedType() ) {
    ddepth = outImage.depth();
  }
  else if ( ddepth < 0 && (ddepth = bitpix2ddepth(_bitpix)) < 0 ) {
    CF_ERROR("Unsupported FITS image with bitpix=%d", _bitpix);
    return false;
  }

  const int cn = channels();
  if ( cn < 1 ) {
    CF_ERROR("Unsupported FITS image with %d channels", cn);
    return false;
  }

  if ( outImage.needed() ) {
    outImage.create(size(), CV_MAKETYPE(ddepth, cn));
    cv::Mat & dst = outImage.getMatRef();
    const int datatype = cvdepth2datatype(ddepth);

    CF_DEBUG("cn=%d", cn);

    if ( cn == 1 ) {
      if ( !read_fits_plane(fp, datatype, 1, dst, _status = 0) ) {
        CF_ERROR("fits_read_pix() mono fails: %s", fits_errmsg(_status));
        return false;
      }
    }
    else if ( (dst.total() * dst.elemSize()) >= FITS_STREAMING_THRESHOLD_BYTES ) {
      for ( int i = 0; i < cn; ++i ) {
        const int target_idx = (cn == 3 && _colorid == COLORID_BGR) ? (2 - i) : i;
        if ( !read_fits_plane_interleaved(fp, datatype, i + 1, dst, target_idx, _status = 0) ) {
          CF_ERROR("fits_read_pix() plane %d fails: %s", i, fits_errmsg(_status));
          return false;
        }
      }
    }
    else {
      std::vector<cv::Mat> planes(cn);
      for ( int i = 0; i < cn; ++i ) {
        const int target_idx = (cn == 3 && _colorid == COLORID_BGR) ? (2 - i) : i;
        planes[target_idx].create(size(), CV_MAKETYPE(ddepth, 1));
        if ( !read_fits_plane(fp, datatype, i + 1, planes[target_idx], _status = 0) ) {
          CF_ERROR("fits_read_pix() plane %d fails: %s", i, fits_errmsg(_status));
          return false;
        }
      }
      cv::merge(planes, dst);
    }
  }

  if ( outWeights.needed() ) {
    bool haveWeights = false;

    if ( _num_hdus > 1 ) {
      int hdu_type = 0;
      fits_movabs_hdu(fp, 2, &hdu_type, &(_status = 0));

      if ( _status == 0 && hdu_type == IMAGE_HDU ) {
        int wbitpix = 0, wnaxis = 0;
        long wnaxes[] = { 0, 0, 1 };
        fits_get_img_param(fp, 3, &wbitpix, &wnaxis, wnaxes, &(_status = 0));

        const int wcn = (wnaxis == 3) ? *(wnaxes + 2) : 1;
        const int wddepth = bitpix2ddepth(wbitpix);

        if ( ( _status == 0) && (wnaxis == 2 || wnaxis == 3) && (wnaxes[0] == _naxes[0]) && (wnaxes[1] == _naxes[1])
            && (wcn == 1 || wcn == cn) && wddepth >= 0 ) {
          outWeights.create(size(), CV_MAKETYPE(wddepth, wcn));
          cv::Mat & dstw = outWeights.getMatRef();
          if ( !read_fits_mat(fp, cvdepth2datatype(wddepth), dstw, _colorid, _status = 0) ) {
            CF_ERROR("fits_read_pix() weights fails: %s", fits_errmsg(_status));
            return false;
          }
          haveWeights = true;
        }
      }

      if ( _status != 0 ) {
        CF_ERROR("Error reading weights extension layer: %s", fits_errmsg(_status));
        _status = 0;
      }

      int back_hdu_type = 0;
      fits_movabs_hdu(fp, 1, &back_hdu_type, &(_status = 0));
    }

    if ( !haveWeights ) {
      outWeights.release();
    }
  }

  return true;
}

bool c_fits_reader::read(const std::string & filename,
    cv::OutputArray output_image,
    enum COLORID * output_colorid,
    int ddepth,
    cv::OutputArray outWeights /*= cv::noArray()*/)
{
  c_fits_reader fits(filename);
  if ( output_colorid ) {
    *output_colorid = fits.colorid();
  }

  return fits.read(output_image, ddepth, outWeights);
}

bool c_fits_writer::write(const std::string & filename, cv::InputArray image, enum COLORID colorid,
    cv::InputArray weights /* = cv::noArray() */)
{
  if( filename.empty() || image.empty() ) {
    CF_ERROR("Empty filename or image array in c_fits_writer::write");
    return false;
  }

  const cv::Mat src = image.getMat();
  const int cn = src.channels();
  const bool is_bayer = (cn == 1) && is_bayer_pattern(colorid);

  if ( !weights.empty() ) {
    if ( weights.channels() != 1 && weights.channels() != image.channels() ) {
      CF_ERROR("c_fits_writer: Not supported weights.channels()=%d (expected 1 or %d)",
          weights.channels(), image.channels());
      return false;
    }

    if ( weights.size() != image.size() ) {
      CF_ERROR("c_fits_writer: image (%dx%d) and mask (weights) sizes %dx%d do not match",
          image.cols(), image.rows(), weights.cols(), weights.rows());
      return false;
    }
  }

  _status = 0;

  // Create a file with overwriting via "!"
  const std::string fits_path = "!" + filename;
  if( fits_create_file(&fp, fits_path.c_str(), &_status) ) {
    CF_ERROR("fits_create_file('%s') fails: %s", filename.c_str(), fits_errmsg(_status));
    return false;
  }


  // BITPIX based on image.depth()
  int bitpix = BYTE_IMG, datatype = TBYTE;
  if( !cvdepth2fits(src.depth(), &bitpix, &datatype) ) {
    CF_ERROR("Unsupported cv::Mat depth=%d", src.depth());
    close();
    return false;
  }

  const int naxis = (cn > 1) ? 3 : 2;
  long naxes_img[3] = { src.cols, src.rows, cn };

  if( fits_create_img(fp, bitpix, naxis, naxes_img, &_status) ) {
    CF_ERROR("fits_create_img(HDU 0) fails: %s", fits_errmsg(_status));
    close();
    return false;
  }

  if ( is_bayer ) {
    const char * bayer_str = colorid2fits(colorid);
    if ( bayer_str != nullptr ) {
      fits_write_key(fp, TSTRING, "BAYERPAT", (void*) bayer_str, "Bayer color pattern", &_status);
    }
  }
  else if ( cn == 3 ) {
    // Check if COLORTYP is not already provided in _header
    bool has_colortyp = false;
    for ( const auto & key : _header ) {
      if ( strcasecmp(key.name.c_str(), "COLORTYP") == 0 ) {
        has_colortyp = true;
        break;
      }
    }
    if ( !has_colortyp ) {
      const char * color_str = colorid2fits((colorid == COLORID_RGB || colorid == COLORID_BGR) ? colorid : COLORID_BGR);
      if ( color_str != nullptr ) {
        fits_write_key(fp, TSTRING, "COLORTYP", (void*) color_str, "Color channel order", &_status);
      }
    }
  }

  if ( _bpp ) {
    fits_write_key(fp, TINT, "BITDEPTH", &_bpp, "Effective bits per pixel", &_status);
  }

  for( const auto & key : _header ) {
    if( !key.name.empty() ) {
      fits_write_key(fp, TSTRING, key.name.c_str(), (void*) key.value.c_str(), key.comment.c_str(), &_status);
      if( _status ) {
        CF_ERROR("fits_write_key() fails: %s", fits_errmsg(_status));
        close();
        return false;
      }
    }
  }

  if ( !write_fits_mat(fp, datatype, src, colorid, _status = 0) ) {
    CF_ERROR("fits_write_pix() fails: %s", fits_errmsg(_status));
    close();
    return false;
  }

  if ( !weights.empty() ) {
    int wbitpix = BYTE_IMG, wdatatype = TBYTE;
    if ( !cvdepth2fits(weights.depth(), &wbitpix, &wdatatype) ) {
      CF_ERROR("Unsupported weights.depth()=%d", weights.depth());
      close();
      return false;
    }

    const cv::Mat wsrc = weights.getMat();
    const int wcn = wsrc.channels();
    const int wnaxis = (wcn > 1) ? 3 : 2;
    long wnaxes[] = { wsrc.cols, wsrc.rows, wcn };

    if ( fits_create_img(fp, wbitpix, wnaxis, wnaxes, &_status) ) {
      CF_ERROR("fits_create_img(HDU 1) failed: %s", fits_errmsg(_status));
      close();
      return false;
    }

    const char * ext_name = (wsrc.depth() == CV_8U) ? "MASK" : "WEIGHTS";
    fits_write_key(fp, TSTRING, "EXTNAME", (void*) ext_name, "Extension Layer Name", &_status);

    // If weights is multi-channel then pass the same colorid so that the BGR/RGB order matches the main HDU
    if ( !write_fits_mat(fp, wdatatype, wsrc, colorid, _status = 0) ) {
      CF_ERROR("Error writing extension pixels: %s", fits_errmsg(_status));
      close();
      return false;
    }
  }

  close();
  return true;
}

#endif // HAVE_CFITSIO
