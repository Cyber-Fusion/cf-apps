#include "detection/jpeg_decode.hpp"
#include <csetjmp>
#include <cstdio>
#include <jpeglib.h>
#include <stdexcept>
#include <string>

// jerror declarations depend on jpeglib version macros.
#include <jerror.h>

namespace detection {
struct JpegDecoder::State {
  struct Error {
    jpeg_error_mgr api{};
    jmp_buf jump;
    char message[JMSG_LENGTH_MAX]{};
  } error;
  jpeg_decompress_struct decoder{};
  std::vector<uint8_t> pixels;

  State() {
    decoder.err = jpeg_std_error(&error.api);
    error.api.error_exit = [](j_common_ptr info) {
      auto *error = reinterpret_cast<Error *>(info->err);
      (*info->err->format_message)(info, error->message);
      longjmp(error->jump, 1);
    };
    // A truncated frame is refused, not painted with synthetic trailing pixels.
    error.api.emit_message = [](j_common_ptr info, int level) {
      if (level < 0 && info->err->msg_code != JWRN_EXTRANEOUS_DATA)
        info->err->error_exit(info);
    };
    // Creation can fail too (allocation): its error_exit needs a jump target.
    if (setjmp(error.jump)) {
      jpeg_destroy_decompress(&decoder);
      throw std::runtime_error(std::string("JPEG decoder: ") + error.message);
    }
    jpeg_create_decompress(&decoder);
  }
  ~State() { jpeg_destroy_decompress(&decoder); }
};

JpegDecoder::JpegDecoder() : state_(std::make_unique<State>()) {}
JpegDecoder::~JpegDecoder() = default;

JpegDecoder::Image JpegDecoder::decode(const uint8_t *data, size_t size,
                                       unsigned scale) {
  if (scale != 1 && scale != 2 && scale != 4 && scale != 8)
    throw std::invalid_argument("JPEG decode scale must be 1, 2, 4 or 8");
  if (data == nullptr || size < 4)
    throw std::runtime_error("empty JPEG");
  State &s = *state_;
  jpeg_decompress_struct &d = s.decoder;
  if (setjmp(s.error.jump)) {
    jpeg_abort_decompress(&d);
    throw std::runtime_error(std::string("JPEG decode: ") + s.error.message);
  }
  jpeg_mem_src(&d, data, static_cast<unsigned long>(size));
  jpeg_read_header(&d, TRUE);
  d.out_color_space = JCS_RGB;
  d.scale_num = 1;
  d.scale_denom = scale;
  d.dct_method = JDCT_ISLOW;
  jpeg_calc_output_dimensions(&d);
  const unsigned w = d.output_width, h = d.output_height;
  const size_t stride = static_cast<size_t>(w) * 3;
  // An allocation failure is a C++ exception, not a libjpeg error: abort here
  // so the next decode starts from a clean state.
  try {
    s.pixels.resize(stride * h);
  } catch (...) {
    jpeg_abort_decompress(&d);
    throw;
  }
  jpeg_start_decompress(&d);
  while (d.output_scanline < h) {
    JSAMPROW row = s.pixels.data() + stride * d.output_scanline;
    jpeg_read_scanlines(&d, &row, 1);
  }
  jpeg_finish_decompress(&d);
  return Image{w, h, s.pixels.data()};
}
} // namespace detection
