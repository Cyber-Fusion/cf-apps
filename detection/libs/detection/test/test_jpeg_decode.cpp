#include "detection/jpeg_decode.hpp"
#include <cstdlib>
#include <gtest/gtest.h>
#include <jpeglib.h>
#include <vector>

namespace {
// A frame whose left half is red and right half blue, flat enough to survive
// JPEG.
std::vector<uint8_t> two_halves(unsigned w, unsigned h) {
  jpeg_compress_struct c{};
  jpeg_error_mgr error{};
  c.err = jpeg_std_error(&error);
  jpeg_create_compress(&c);
  unsigned char *output = nullptr;
  unsigned long size = 0;
  jpeg_mem_dest(&c, &output, &size);
  c.image_width = w;
  c.image_height = h;
  c.input_components = 3;
  c.in_color_space = JCS_RGB;
  jpeg_set_defaults(&c);
  jpeg_set_quality(&c, 95, TRUE);
  jpeg_start_compress(&c, TRUE);
  std::vector<uint8_t> row(w * 3);
  for (unsigned x = 0; x < w; ++x) {
    row[x * 3 + 0] = x < w / 2 ? 220 : 20;
    row[x * 3 + 1] = 20;
    row[x * 3 + 2] = x < w / 2 ? 20 : 220;
  }
  while (c.next_scanline < h) {
    JSAMPROW ptr = row.data();
    jpeg_write_scanlines(&c, &ptr, 1);
  }
  jpeg_finish_compress(&c);
  std::vector<uint8_t> bytes(output, output + size);
  std::free(output);
  jpeg_destroy_compress(&c);
  return bytes;
}
} // namespace

TEST(Decode, AnUprightFrameAtHalfSizeKeepsItsColoursWhereTheyWere) {
  detection::JpegDecoder decoder;
  const auto frame = two_halves(768, 1024);
  const auto image = decoder.decode(frame.data(), frame.size(), 2);
  ASSERT_EQ(image.width, 384u);
  ASSERT_EQ(image.height, 512u);
  const uint8_t *left = image.rgb + (256 * 384 + 96) * 3;
  const uint8_t *right = image.rgb + (256 * 384 + 288) * 3;
  EXPECT_GT(left[0], 180);
  EXPECT_LT(left[2], 60);
  EXPECT_LT(right[0], 60);
  EXPECT_GT(right[2], 180);
  const auto full = decoder.decode(frame.data(), frame.size(), 1);
  EXPECT_EQ(full.width, 768u);
  EXPECT_EQ(full.height, 1024u);
}

TEST(Decode, ACorruptOrTruncatedFrameIsRefusedAndTheDecoderStaysUsable) {
  detection::JpegDecoder decoder;
  const auto frame = two_halves(64, 64);
  const uint8_t junk[] = {0, 1, 2, 3, 4};
  EXPECT_THROW(decoder.decode(junk, sizeof junk, 2), std::runtime_error);
  EXPECT_THROW(decoder.decode(frame.data(), frame.size() / 3, 2),
               std::runtime_error);
  EXPECT_THROW(decoder.decode(frame.data(), frame.size(), 3),
               std::invalid_argument);
  const auto image = decoder.decode(frame.data(), frame.size(), 2);
  EXPECT_EQ(image.width, 32u);
}
