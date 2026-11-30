// detection_engine: the engine's provisioning and its check, run by the
// app's `make engine`.
//
//   detection_engine build <onnx> <onnx sha256> <engine>
//       the caller checked the ONNX's sha256
//   detection_engine check <onnx sha256> <engine>
//       exit 0 when the engine's key matches this machine, 1 with why not
#include <cstdio>
#include <exception>
#include <string>

#include "detection/network/engine.hpp"

namespace {

int usage() {
  std::fprintf(
      stderr,
      "usage: detection_engine build <onnx> <onnx sha256> <engine>\n"
      "       detection_engine check <onnx sha256> <engine>\n");
  return 2;
}

} // namespace

int main(int argc, char **argv) {
  using namespace detection::network;
  try {
    const std::string verb = argc > 1 ? argv[1] : "";
    if (verb == "build" && argc == 5) {
      build_engine(argv[2], argv[4], current_key(argv[3]));
      std::printf("built %s\n%s", argv[4],
                  current_key(argv[3]).to_text().c_str());
      return 0;
    }
    if (verb == "check" && argc == 4) {
      const std::string problem = engine_problem(argv[3], current_key(argv[2]));
      std::printf("%s\n", problem.empty()
                              ? "the engine's key matches this machine"
                              : problem.c_str());
      return problem.empty() ? 0 : 1;
    }
    return usage();
  } catch (const std::exception &e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }
}
