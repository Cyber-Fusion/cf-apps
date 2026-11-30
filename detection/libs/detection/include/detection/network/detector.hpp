// The person detector's network on the GPU: a TensorRT engine of D-FINE-N
// (COCO, Apache-2.0; its provenance in the app's NOTICE), built on the board
// from its ONNX once (the app's `make engine`), never while the detector
// runs. One inference at a time on a
// lowest-priority CUDA stream; the host waits by blocking, never spinning.
// Preprocessing runs on the GPU: an RGB picture of any size is resized to the
// network's 640 x 640 (bilinear, 0..1, no normalisation: the model's own
// reference preprocessing) and its boxes come back in that picture's pixels.
#pragma once

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "detection/boxes.hpp"

namespace detection::network {

/// The GPU or TensorRT failed (not a bad picture): the CUDA context may be
/// unusable from here on, so the detector refuses every later call and its
/// owner should stop (a process restart is the recovery).
struct DetectorFault : std::runtime_error {
  using std::runtime_error::runtime_error;
};

/// The network, loaded from a serialized engine.
class Detector {
public:
  /// Loads `engine_path`; throws std::runtime_error when it is missing, was
  /// built for another TensorRT or GPU, or its tensors are not the export's
  /// (images, orig_target_sizes -> labels, boxes, scores).
  explicit Detector(const std::string &engine_path);
  ~Detector();
  Detector(const Detector &) = delete;
  Detector &operator=(const Detector &) = delete;

  /// One picture, RGB8 rows (width * 3 bytes each): into `out` the detections
  /// of `label` (-1: every class) scoring at least `min_score`, best first.
  /// `out` keeps its capacity.
  void detect(const std::uint8_t *rgb, int width, int height, float min_score,
              std::vector<Detection> &out, int label = 0);

  /// The GPU time of the last `detect`, preprocessing included (CUDA events),
  /// ms.
  float last_gpu_ms() const;

private:
  void run(const std::uint8_t *rgb, int width, int height, float min_score,
           std::vector<Detection> &out, int label);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace detection::network
