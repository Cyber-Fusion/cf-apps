#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace detection {
// Decodes a camera frame to RGB at 1/1, 1/2, 1/4 or 1/8 of its size, scaled in
// the IDCT (the pixels a smaller picture never needs are not computed; the
// entropy decode is still paid in full). The robot publishes its cameras'
// frames as JPEG, as they come off the sensor: the detector takes a half-size
// upright picture of each. Reuses its codec and buffer; each instance belongs
// to one thread. Throws std::runtime_error on a corrupt or truncated frame.
class JpegDecoder {
public:
  struct Image {
    unsigned width = 0;
    unsigned height = 0;
    const uint8_t *rgb =
        nullptr; // width * height * 3, valid until the next decode
  };
  JpegDecoder();
  ~JpegDecoder();
  JpegDecoder(const JpegDecoder &) = delete;
  JpegDecoder &operator=(const JpegDecoder &) = delete;
  // `scale` is the denominator: 1, 2, 4 or 8.
  Image decode(const uint8_t *data, size_t size, unsigned scale);

private:
  struct State;
  std::unique_ptr<State> state_;
};
} // namespace detection
