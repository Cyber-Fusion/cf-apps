#include "detection/network/engine.hpp"

#include <NvInfer.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdexcept>

namespace detection::network {

namespace {

// The builder's last error, kept under a lock (TensorRT may log from its own
// threads).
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

/// Writes `bytes` to `path` whole or not at all: a temporary beside it, renamed
/// over it.
void write_whole(const std::string &path, const void *bytes, std::size_t size) {
  const std::string temporary = path + ".partial";
  {
    std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
    out.write(static_cast<const char *>(bytes),
              static_cast<std::streamsize>(size));
    if (!out.flush())
      throw std::runtime_error("detection engine: cannot write " + temporary);
  }
  std::filesystem::rename(temporary, path);
}

} // namespace

EngineKey current_key(const std::string &onnx_sha256) {
  const int v = getInferLibVersion(); // major * 10000 + minor * 100 + patch
  EngineKey key;
  key.onnx_sha256 = onnx_sha256;
  key.tensorrt = std::to_string(v / 10000) + "." +
                 std::to_string(v / 100 % 100) + "." + std::to_string(v % 100) +
                 "." + std::to_string(getInferLibBuildVersion());
  cudaDeviceProp props{};
  if (cudaGetDeviceProperties(&props, 0) != cudaSuccess)
    throw std::runtime_error("detection engine: no CUDA device");
  key.gpu = props.name;
  key.sm = props.major * 10 + props.minor;
  return key;
}

void build_engine(const std::string &onnx_path, const std::string &engine_path,
                  const EngineKey &key) {
  Logger logger;
  const auto failed = [&](const std::string &what) {
    return std::runtime_error("detection engine: " + what + ": " +
                              logger.last_error());
  };
  std::unique_ptr<nvinfer1::IBuilder> builder(
      nvinfer1::createInferBuilder(logger));
  if (!builder)
    throw failed("no TensorRT builder");
  std::unique_ptr<nvinfer1::INetworkDefinition> network(
      builder->createNetworkV2(0));
  std::unique_ptr<nvonnxparser::IParser> parser(
      nvonnxparser::createParser(*network, logger));
  if (!network || !parser)
    throw failed("no network or ONNX parser");
  if (!parser->parseFromFile(
          onnx_path.c_str(),
          static_cast<int>(nvinfer1::ILogger::Severity::kERROR)))
    throw failed("cannot parse " + onnx_path);
  std::unique_ptr<nvinfer1::IBuilderConfig> config(
      builder->createBuilderConfig());
  if (!config)
    throw failed("no builder configuration");
  // FP16 as measured on the robot (6.5 ms beside GLIM). TensorRT 10.16
  // deprecates the flag in favour of strongly typed networks, which would need
  // an FP16 export of the ONNX: kept until then.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  config->setFlag(nvinfer1::BuilderFlag::kFP16);
#pragma GCC diagnostic pop
  std::unique_ptr<nvinfer1::IHostMemory> serialized(
      builder->buildSerializedNetwork(*network, *config));
  if (!serialized)
    throw failed("the build failed");
  // The key goes first and comes back last, so an interrupted build leaves an
  // engine with no key (refused), never a new engine under an old key.
  std::filesystem::remove(engine_path + ".key");
  write_whole(engine_path, serialized->data(), serialized->size());
  const std::string text = key.to_text();
  write_whole(engine_path + ".key", text.data(), text.size());
}

std::string engine_problem(const std::string &engine_path,
                           const EngineKey &expected) {
  if (!std::filesystem::exists(engine_path))
    return "no engine at " + engine_path +
           " (make engine builds it)";
  std::ifstream in(engine_path + ".key");
  const std::string text((std::istreambuf_iterator<char>(in)),
                         std::istreambuf_iterator<char>());
  const auto key = EngineKey::parse(text);
  if (!key)
    return "the engine at " + engine_path + " has no readable key; rebuild it";
  const std::string difference = expected.difference(*key);
  return difference.empty() ? std::string{}
                            : "the engine's key differs in " + difference;
}

} // namespace detection::network
