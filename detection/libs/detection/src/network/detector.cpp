#include "detection/network/detector.hpp"

#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <mutex>
#include <stdexcept>
#include <string>

#include "preprocess.hpp"

namespace detection::network {
namespace {

void check(cudaError_t e, const char *what) {
  if (e != cudaSuccess)
    throw DetectorFault(std::string(what) + ": " + cudaGetErrorString(e));
}

// TensorRT may log from its own threads: the last error is kept in a fixed
// buffer under a lock, with no allocation in the noexcept callback.
class Logger : public nvinfer1::ILogger {
public:
  void log(Severity severity, const char *msg) noexcept override {
    if (severity > Severity::kERROR || msg == nullptr)
      return;
    std::lock_guard<std::mutex> lock(mutex_);
    std::snprintf(last_, sizeof last_, "%s", msg);
  }
  std::string last_error() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_;
  }

private:
  mutable std::mutex mutex_;
  char last_[512] = {};
};

constexpr int kSide = 640;    // the export's fixed input
constexpr int kQueries = 300; // and its fixed output

} // namespace

struct Detector::Impl {
  Logger logger;
  std::unique_ptr<nvinfer1::IRuntime> runtime;
  std::unique_ptr<nvinfer1::ICudaEngine> engine;
  std::unique_ptr<nvinfer1::IExecutionContext> context;
  cudaStream_t stream = nullptr;
  cudaEvent_t start = nullptr, stop = nullptr;
  float *d_images = nullptr;
  int64_t *d_sizes = nullptr;
  int64_t *d_labels = nullptr;
  float *d_boxes = nullptr, *d_scores = nullptr;
  uint8_t *d_rgb = nullptr;
  size_t rgb_capacity = 0;
  int64_t *h_labels = nullptr, *h_sizes = nullptr;
  float *h_boxes = nullptr, *h_scores = nullptr;
  int last_w = -1, last_h = -1;
  float gpu_ms = 0.0f;
  bool broken = false;

  ~Impl() {
    cudaFree(d_images);
    cudaFree(d_sizes);
    cudaFree(d_labels);
    cudaFree(d_boxes);
    cudaFree(d_scores);
    cudaFree(d_rgb);
    cudaFreeHost(h_labels);
    cudaFreeHost(h_boxes);
    cudaFreeHost(h_scores);
    cudaFreeHost(h_sizes);
    if (start)
      cudaEventDestroy(start);
    if (stop)
      cudaEventDestroy(stop);
    if (stream)
      cudaStreamDestroy(stream);
    context.reset();
    engine.reset();
    runtime.reset();
  }

  void expect(const char *name, nvinfer1::DataType type,
              std::initializer_list<int64_t> dims) {
    const auto shape = engine->getTensorShape(name);
    bool ok = shape.nbDims == static_cast<int32_t>(dims.size()) &&
              engine->getTensorDataType(name) == type;
    int i = 0;
    for (int64_t d : dims)
      ok = ok && shape.d[i++] == d;
    if (!ok)
      throw std::runtime_error(std::string("detection engine: tensor '") +
                               name + "' is not the export's (type or shape)");
  }
};

Detector::Detector(const std::string &engine_path)
    : impl_(std::make_unique<Impl>()) {
  std::ifstream f(engine_path, std::ios::binary);
  if (!f)
    throw std::runtime_error("detection engine: cannot read " + engine_path);
  const std::string blob((std::istreambuf_iterator<char>(f)),
                         std::istreambuf_iterator<char>());
  // The host waits for the GPU by blocking on the event, not by spinning a
  // core.
  cudaSetDeviceFlags(cudaDeviceScheduleBlockingSync);
  Impl &m = *impl_;
  m.runtime.reset(nvinfer1::createInferRuntime(m.logger));
  if (!m.runtime)
    throw std::runtime_error("detection engine: no TensorRT runtime");
  m.engine.reset(m.runtime->deserializeCudaEngine(blob.data(), blob.size()));
  if (!m.engine)
    throw std::runtime_error(
        "detection engine: " + engine_path +
        " does not load (built for another TensorRT or GPU?): " +
        m.logger.last_error());
  m.expect("images", nvinfer1::DataType::kFLOAT, {1, 3, kSide, kSide});
  m.expect("orig_target_sizes", nvinfer1::DataType::kINT64, {1, 2});
  m.expect("labels", nvinfer1::DataType::kINT64, {1, kQueries});
  m.expect("boxes", nvinfer1::DataType::kFLOAT, {1, kQueries, 4});
  m.expect("scores", nvinfer1::DataType::kFLOAT, {1, kQueries});
  m.context.reset(m.engine->createExecutionContext());
  if (!m.context)
    throw std::runtime_error("detection engine: no execution context: " +
                             m.logger.last_error());

  int least = 0, greatest = 0;
  check(cudaDeviceGetStreamPriorityRange(&least, &greatest),
        "stream priorities");
  check(cudaStreamCreateWithPriority(&m.stream, cudaStreamNonBlocking, least),
        "stream");
  check(cudaEventCreateWithFlags(&m.start, cudaEventBlockingSync), "event");
  check(cudaEventCreateWithFlags(&m.stop, cudaEventBlockingSync), "event");
  check(cudaMalloc(reinterpret_cast<void **>(&m.d_images),
                   sizeof(float) * 3 * kSide * kSide),
        "images");
  check(cudaMalloc(reinterpret_cast<void **>(&m.d_sizes), sizeof(int64_t) * 2),
        "sizes");
  check(cudaMalloc(reinterpret_cast<void **>(&m.d_labels),
                   sizeof(int64_t) * kQueries),
        "labels");
  check(cudaMalloc(reinterpret_cast<void **>(&m.d_boxes),
                   sizeof(float) * 4 * kQueries),
        "boxes");
  check(cudaMalloc(reinterpret_cast<void **>(&m.d_scores),
                   sizeof(float) * kQueries),
        "scores");
  check(cudaMallocHost(reinterpret_cast<void **>(&m.h_labels),
                       sizeof(int64_t) * kQueries),
        "labels");
  check(cudaMallocHost(reinterpret_cast<void **>(&m.h_boxes),
                       sizeof(float) * 4 * kQueries),
        "boxes");
  check(cudaMallocHost(reinterpret_cast<void **>(&m.h_scores),
                       sizeof(float) * kQueries),
        "scores");
  check(cudaMallocHost(reinterpret_cast<void **>(&m.h_sizes),
                       sizeof(int64_t) * 2),
        "sizes");
  bool bound = m.context->setTensorAddress("images", m.d_images) &&
               m.context->setTensorAddress("orig_target_sizes", m.d_sizes) &&
               m.context->setTensorAddress("labels", m.d_labels) &&
               m.context->setTensorAddress("boxes", m.d_boxes) &&
               m.context->setTensorAddress("scores", m.d_scores);
  if (!bound)
    throw std::runtime_error("detection engine: binding the tensors failed");
}

Detector::~Detector() = default;

void Detector::detect(const std::uint8_t *rgb, int width, int height,
                      float min_score, std::vector<Detection> &out, int label) {
  if (rgb == nullptr || width <= 0 || height <= 0)
    throw std::invalid_argument("detect: an empty picture");
  Impl &m = *impl_;
  if (m.broken)
    throw DetectorFault("detection engine: failed before; restart the process");
  try {
    run(rgb, width, height, min_score, out, label);
  } catch (const DetectorFault &) {
    // Whatever was enqueued is drained or abandoned with the context: nothing
    // more is submitted to it.
    m.broken = true;
    cudaStreamSynchronize(m.stream);
    throw;
  }
}

void Detector::run(const std::uint8_t *rgb, int width, int height,
                   float min_score, std::vector<Detection> &out, int label) {
  Impl &m = *impl_;
  const size_t bytes = static_cast<size_t>(width) * height * 3;
  if (bytes > m.rgb_capacity) {
    cudaFree(m.d_rgb);
    m.d_rgb = nullptr;
    check(cudaMalloc(reinterpret_cast<void **>(&m.d_rgb), bytes), "picture");
    m.rgb_capacity = bytes;
  }
  check(cudaEventRecord(m.start, m.stream), "event");
  if (width != m.last_w || height != m.last_h) {
    m.h_sizes[0] = width; // (w, h): the export's orig_target_sizes
    m.h_sizes[1] = height;
    check(cudaMemcpyAsync(m.d_sizes, m.h_sizes, sizeof(int64_t) * 2,
                          cudaMemcpyHostToDevice, m.stream),
          "sizes");
    m.last_w = width;
    m.last_h = height;
  }
  check(cudaMemcpyAsync(m.d_rgb, rgb, bytes, cudaMemcpyHostToDevice, m.stream),
        "picture");
  check(resize_rgb_to_chw(m.d_rgb, width, height, m.d_images, kSide, kSide,
                          m.stream),
        "preprocess");
  if (!m.context->enqueueV3(m.stream))
    throw DetectorFault("detection engine: enqueue failed: " +
                        m.logger.last_error());
  check(cudaMemcpyAsync(m.h_labels, m.d_labels, sizeof(int64_t) * kQueries,
                        cudaMemcpyDeviceToHost, m.stream),
        "labels");
  check(cudaMemcpyAsync(m.h_boxes, m.d_boxes, sizeof(float) * 4 * kQueries,
                        cudaMemcpyDeviceToHost, m.stream),
        "boxes");
  check(cudaMemcpyAsync(m.h_scores, m.d_scores, sizeof(float) * kQueries,
                        cudaMemcpyDeviceToHost, m.stream),
        "scores");
  check(cudaEventRecord(m.stop, m.stream), "event");
  check(cudaEventSynchronize(m.stop), "inference");
  check(cudaEventElapsedTime(&m.gpu_ms, m.start, m.stop), "timing");

  out.clear();
  for (int i = 0; i < kQueries; ++i) {
    if (m.h_scores[i] < min_score || (label >= 0 && m.h_labels[i] != label))
      continue;
    Detection d;
    d.label = static_cast<int>(m.h_labels[i]);
    d.score = m.h_scores[i];
    d.x0 = std::clamp(m.h_boxes[i * 4 + 0], 0.0f, static_cast<float>(width));
    d.y0 = std::clamp(m.h_boxes[i * 4 + 1], 0.0f, static_cast<float>(height));
    d.x1 = std::clamp(m.h_boxes[i * 4 + 2], 0.0f, static_cast<float>(width));
    d.y1 = std::clamp(m.h_boxes[i * 4 + 3], 0.0f, static_cast<float>(height));
    if (d.x1 > d.x0 && d.y1 > d.y0)
      out.push_back(d);
  }
  std::sort(out.begin(), out.end(), [](const Detection &a, const Detection &b) {
    return a.score > b.score;
  });
}

float Detector::last_gpu_ms() const { return impl_->gpu_ms; }

} // namespace detection::network
