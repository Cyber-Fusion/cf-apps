// The network on the board's GPU: needs the engine (DETECTION_ENGINE) and,
// for the person check, a camera frame with a person in it as raw RGB
// (DETECTION_FRAME=path,width,height). Skips without them.
#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>

#include "detection/network/detector.hpp"

using detection::Detection;
using detection::network::Detector;

TEST(Detector, AFrameOfAPersonGivesAPersonAndAGreyFrameNone) {
  const char *engine = std::getenv("DETECTION_ENGINE");
  if (engine == nullptr)
    GTEST_SKIP() << "DETECTION_ENGINE not set";
  Detector detector(engine);
  std::vector<uint8_t> grey(384 * 512 * 3, 128);
  std::vector<Detection> found;
  detector.detect(grey.data(), 384, 512, 0.5f, found);
  EXPECT_TRUE(found.empty());
  EXPECT_GT(detector.last_gpu_ms(), 0.0f);
  const char *frame = std::getenv("DETECTION_FRAME");
  if (frame == nullptr)
    return;
  std::stringstream spec(frame);
  std::string path, w, h;
  std::getline(spec, path, ',');
  std::getline(spec, w, ',');
  std::getline(spec, h, ',');
  std::ifstream f(path, std::ios::binary);
  std::vector<uint8_t> rgb((std::istreambuf_iterator<char>(f)),
                           std::istreambuf_iterator<char>());
  ASSERT_EQ(rgb.size(), static_cast<size_t>(std::stoi(w) * std::stoi(h) * 3));
  detector.detect(rgb.data(), std::stoi(w), std::stoi(h), 0.4f, found);
  ASSERT_FALSE(found.empty());
  EXPECT_EQ(found[0].label, 0);
}

TEST(Detector, AMissingEngineIsRefused) {
  EXPECT_THROW(Detector("/nonexistent.engine"), std::runtime_error);
}
