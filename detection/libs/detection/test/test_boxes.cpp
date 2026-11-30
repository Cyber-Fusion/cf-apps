#include <gtest/gtest.h>

#include <cmath>

#include "detection/boxes.hpp"
#include "detection/budget.hpp"
#include "detection/network/engine_key.hpp"

using namespace detection;

namespace {
constexpr double kDeg = M_PI / 180.0;

/// Camera 1 of a robot, as in the app's detection.yaml.
CameraModel camera1() {
  return CameraModel::from_angles(1, 768, 1024, 670.0, 384.0, 512.0,
                                  -1.0 * kDeg, -1.0 * kDeg, 0.0,
                                  {0.29, 0.03, 0.0});
}
} // namespace

TEST(Camera, LooksAlongBaseXUprightAndTurnsLeftWithYaw) {
  const CameraModel straight = CameraModel::from_angles(
      1, 768, 1024, 670.0, 384.0, 512.0, 0, 0, 0, {0.3, 0.0, 0.0});
  const Vec3 ahead = straight.ray(384.0, 512.0);
  EXPECT_NEAR(ahead.x, 1.0, 1e-12);
  // The image's left is Base +y, its top Base +z.
  EXPECT_GT(straight.ray(0.0, 512.0).y, 0.0);
  EXPECT_GT(straight.ray(384.0, 0.0).z, 0.0);
  const CameraModel left = CameraModel::from_angles(1, 768, 1024, 670.0, 384.0,
                                                    512.0, 10 * kDeg, 0, 0, {});
  EXPECT_NEAR(left.bearing(384.0, 512.0), 10 * kDeg, 1e-12);
  const CameraModel up = CameraModel::from_angles(1, 768, 1024, 670.0, 384.0,
                                                  512.0, 0, 5 * kDeg, 0, {});
  EXPECT_NEAR(std::asin(up.ray(384.0, 512.0).z), 5 * kDeg, 1e-12);
  // A half-size picture: the same line of sight at half the pixels.
  const CameraModel half = camera1().scaled(0.5);
  const Vec3 a = camera1().ray(100.5, 300.5), b = half.ray(50.0, 150.0);
  EXPECT_NEAR(a.x, b.x, 1e-12);
  EXPECT_NEAR(a.y, b.y, 1e-12);
}

TEST(Boxes, NearIdenticalBoxesAreSuppressedButABoxInsideAnotherIsKept) {
  // a and b: one person boxed twice. c inside a: a child in front of an adult,
  // kept.
  std::vector<Detection> boxes = {{0, 0.8f, 100, 100, 200, 400},
                                  {0, 0.6f, 105, 102, 205, 395},
                                  {0, 0.5f, 110, 100, 190, 220},
                                  {0, 0.5f, 400, 100, 500, 400}};
  suppress(boxes, 0.6);
  ASSERT_EQ(boxes.size(), 3u);
  EXPECT_EQ(boxes[0].x0, 100);
  EXPECT_EQ(boxes[1].x0, 110);
  EXPECT_EQ(boxes[2].x0, 400);
}

TEST(Boxes, AFrameCarriesItsBearingsFromTheCamerasCentreAndItsBest32) {
  const CameraModel cam = camera1().scaled(0.5);
  std::vector<Detection> boxes;
  for (int k = 0; k < 40; ++k)
    boxes.push_back({0, 0.9f - k * 0.01f, 150.0f, 100.0f, 230.0f, 500.0f});
  const Frame f = frame_of(cam, 12.5, boxes);
  EXPECT_EQ((f.camera_id), 1u);
  EXPECT_EQ(f.stamp, 12.5);
  EXPECT_EQ((f.image_w), 384u);
  EXPECT_EQ((f.image_h), 512u);
  EXPECT_EQ(f.origin_x, 0.29);
  EXPECT_EQ(f.origin_y, 0.03);
  ASSERT_EQ(f.box_count, Frame::kMaxBoxes);
  EXPECT_FLOAT_EQ(f.boxes[0].score, 0.9f);
  // Left above right; the box inside the frame's field; the frame about 60
  // degrees wide.
  EXPECT_GT(f.boxes[0].bearing_left, f.boxes[0].bearing_right);
  EXPECT_LT(f.boxes[0].bearing_left, f.bearing_left);
  EXPECT_GT(f.boxes[0].bearing_right, f.bearing_right);
  EXPECT_NEAR(f.bearing_left - f.bearing_right, 2.0 * std::atan(384.0 / 670.0),
              0.02);
  // A person seen straight through the box's centre lies at its bearing from
  // the camera.
  const double u = (150.0 + 230.0) / 2.0;
  const Vec3 r = cam.ray(u, 300.0);
  const double a = std::atan2(r.y, r.x);
  EXPECT_LT(a, f.boxes[0].bearing_left);
  EXPECT_GT(a, f.boxes[0].bearing_right);
}

TEST(Boxes, BoxesOfAHalfSizeDecodeComeBackInTheCalibratedFramesPixels) {
  const CameraModel cam = camera1();
  const std::vector<Detection> half = {{0, 0.9f, 75.0f, 50.0f, 115.0f, 250.0f}};
  const Frame f = frame_of(cam, 1.0, half, 2.0);
  EXPECT_EQ(f.boxes[0].box,
            (std::array<float, 4>{150.0f, 100.0f, 230.0f, 500.0f}));
  EXPECT_EQ((f.image_w), 768u);
  EXPECT_NEAR(f.boxes[0].bearing_left, cam.bearing(150.0, 300.0), 1e-6);
}

TEST(Budget, TenInferencesASecondAtMostAndAnOverrunDelaysTheNext) {
  GpuBudget budget;
  int admitted = 0;
  for (int i = 0; i < 100; ++i) { // asked at 50 Hz for 2 s
    if (budget.admit(i * 0.02)) {
      ++admitted;
      budget.settle(7.0);
    }
  }
  EXPECT_GE(admitted, 18);
  EXPECT_LE(admitted, 23);
  // A 150 ms inference spends the whole burst and more: nothing for a while
  // after it.
  GpuBudget slow;
  ASSERT_TRUE(slow.admit(0.0));
  slow.settle(150.0);
  EXPECT_FALSE(slow.admit(0.2));
  EXPECT_FALSE(slow.admit(0.6));
  EXPECT_TRUE(slow.admit(1.6));
  // The expected cost is the slowest of the last twenty.
  for (int i = 0; i < 20; ++i)
    slow.settle(5.0);
  EXPECT_EQ(slow.expected_ms(), 5.0);
}

TEST(EngineKey, RoundTripsRefusesWhatItDidNotWriteAndSaysWhatDiffers) {
  using network::EngineKey;
  const EngineKey key{std::string(64, 'a'), "10.16.1.11", "Orin", 87};
  EXPECT_EQ(EngineKey::parse(key.to_text()), key);
  EXPECT_FALSE(EngineKey::parse(""));
  EXPECT_FALSE(EngineKey::parse("onnx_sha256=abc\ntensorrt=1\ngpu=x\nsm=87\n"));
  EXPECT_FALSE(EngineKey::parse(key.to_text() + "sm=86\n"));
  EXPECT_FALSE(EngineKey::parse(key.to_text() + "colour=blue\n"));
  EXPECT_FALSE(EngineKey::parse("onnx_sha256=" + std::string(64, 'a') +
                                "\ntensorrt=1\ngpu=x\nsm=8x\n"));
  EngineKey other = key;
  EXPECT_TRUE(key.difference(other).empty());
  other.tensorrt = "11.4.0.106";
  EXPECT_NE(key.difference(other).find("TensorRT"), std::string::npos);
  other = key;
  other.sm = 86;
  EXPECT_NE(key.difference(other).find("GPU"), std::string::npos);
}

TEST(EngineKey, TheModelsListNamesEachOnnxsHash) {
  const std::string sha(64, 'c');
  const std::string list =
      sha + "  dfine.onnx\n" + std::string(64, 'd') + "  other.onnx\n";
  EXPECT_EQ(network::sha256_in(list, "dfine.onnx"), sha);
  EXPECT_EQ(network::sha256_in(list, "missing.onnx"), "");
  EXPECT_EQ(network::sha256_in("xyz  dfine.onnx\n", "dfine.onnx"), "");
  EXPECT_EQ(
      network::sha256_in(std::string(64, 'G') + "  dfine.onnx\n", "dfine.onnx"),
      "");
}
