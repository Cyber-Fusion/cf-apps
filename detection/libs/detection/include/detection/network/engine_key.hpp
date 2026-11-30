// What a serialized TensorRT engine was built from and for: the ONNX's sha256,
// TensorRT's version, the GPU and its compute capability. An engine runs only
// where all four match, so the node refuses another key (NO_ENGINE) instead of
// failing at deserialisation. Stored
// beside the engine as `<engine>.key`, one `name=value` a line. CPU only.
#pragma once

#include <optional>
#include <sstream>
#include <string>

namespace detection::network {

/// The four things an engine is bound to.
struct EngineKey {
  std::string onnx_sha256;
  /// TensorRT's version, major.minor.patch.build.
  std::string tensorrt;
  /// The GPU's name and compute capability (87: the Orin).
  std::string gpu;
  int sm = 0;

  bool operator==(const EngineKey &) const = default;

  std::string to_text() const {
    std::ostringstream out;
    out << "onnx_sha256=" << onnx_sha256 << "\ntensorrt=" << tensorrt
        << "\ngpu=" << gpu << "\nsm=" << sm << "\n";
    return out.str();
  }

  /// The key a `to_text` wrote; nothing for anything else (a field missing,
  /// unknown, empty or twice; a sha256 not 64 characters; an sm not a positive
  /// number).
  static std::optional<EngineKey> parse(const std::string &text) {
    EngineKey k;
    unsigned seen = 0;
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty())
        continue;
      const auto eq = line.find('=');
      if (eq == std::string::npos || eq + 1 == line.size())
        return std::nullopt;
      const std::string name = line.substr(0, eq), value = line.substr(eq + 1);
      unsigned bit = 0;
      if (name == "onnx_sha256" && value.size() == 64) {
        bit = 1;
        k.onnx_sha256 = value;
      } else if (name == "tensorrt") {
        bit = 2;
        k.tensorrt = value;
      } else if (name == "gpu") {
        bit = 4;
        k.gpu = value;
      } else if (name == "sm" &&
                 value.find_first_not_of("0123456789") == std::string::npos &&
                 value.size() < 4) {
        bit = 8;
        k.sm = std::stoi(value);
      }
      if (bit == 0 || (seen & bit) || (bit == 8 && k.sm == 0))
        return std::nullopt;
      seen |= bit;
    }
    return seen == 15 ? std::optional<EngineKey>(k) : std::nullopt;
  }

  /// What differs from the engine's key, for the operator ("the TensorRT
  /// version: 10.16.1.11 here, 11.4.0.106 in the engine's key"); empty when
  /// they match.
  std::string difference(const EngineKey &engine) const {
    if (onnx_sha256 != engine.onnx_sha256)
      return "the ONNX: " + onnx_sha256 + " here, " + engine.onnx_sha256 +
             " in the engine's key";
    if (tensorrt != engine.tensorrt)
      return "the TensorRT version: " + tensorrt + " here, " + engine.tensorrt +
             " in the engine's key";
    if (gpu != engine.gpu || sm != engine.sm)
      return "the GPU: " + gpu + " (sm " + std::to_string(sm) + ") here, " +
             engine.gpu + " (sm " + std::to_string(engine.sm) +
             ") in the engine's key";
    return {};
  }
};

/// The sha256 of `name` in a `sha256sum` list (the image's models.sha256);
/// empty when absent or not 64 hex digits.
inline std::string sha256_in(const std::string &list, const std::string &name) {
  std::istringstream in(list);
  std::string line;
  while (std::getline(in, line)) {
    if (line.size() > 66 && line.compare(64, 2, "  ") == 0 &&
        line.substr(66) == name &&
        line.find_first_not_of("0123456789abcdef") >= 64)
      return line.substr(0, 64);
  }
  return {};
}

} // namespace detection::network
