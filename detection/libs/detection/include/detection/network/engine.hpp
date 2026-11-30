// The engine's provisioning and its check: built on the robot from the ONNX
// (FP16, about 8 to 13 minutes and 3.4 GB of host memory on the Orin:
// provisioning only, with the robot down), its key written beside it; loaded
// only where the key matches.
#pragma once

#include <string>

#include "detection/network/engine_key.hpp"

namespace detection::network {

/// This machine's key for an ONNX of `onnx_sha256`: TensorRT's version and the
/// GPU, asked of them.
EngineKey current_key(const std::string &onnx_sha256);

/// Builds the FP16 engine of `onnx_path` (the caller checked its sha256 against
/// `key`) into `engine_path` and its key into `engine_path + ".key"`, each
/// written whole or not at all, the key last: an interrupted build leaves an
/// engine with no key (refused), never a new engine under an old key. Throws
/// std::runtime_error with TensorRT's last error.
void build_engine(const std::string &onnx_path, const std::string &engine_path,
                  const EngineKey &key);

/// Why the engine at `engine_path` is not this machine's under `expected`:
/// missing, no key, another key; empty when its key matches (whether it
/// deserialises is the loader's to find).
std::string engine_problem(const std::string &engine_path,
                           const EngineKey &expected);

} // namespace detection::network
