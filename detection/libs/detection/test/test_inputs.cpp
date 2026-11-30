#include <gtest/gtest.h>

#include <cstring>

#include "detection/inputs.hpp"

using namespace detection;

namespace {

/// A packed cloud as the robot's LiDAR driver publishes it: x y z intensity float32, ring uint16, timestamp
/// float64 (22 B).
std::vector<std::uint8_t>
packed(const std::vector<std::array<double, 4>> &points) {
  std::vector<std::uint8_t> data(points.size() * 26, 0);
  for (std::size_t i = 0; i < points.size(); ++i) {
    std::uint8_t *p = data.data() + i * 26;
    const float x = static_cast<float>(points[i][0]),
                y = static_cast<float>(points[i][1]),
                z = static_cast<float>(points[i][2]);
    std::memcpy(p, &x, 4);
    std::memcpy(p + 4, &y, 4);
    std::memcpy(p + 8, &z, 4);
    std::memcpy(p + 18, &points[i][3], 8);
  }
  return data;
}

CloudLayout packed(std::uint32_t n) {
  CloudLayout l;
  l.width = n;
  l.height = 1;
  l.point_step = 26;
  l.row_step = 26 * n;
  l.x = 0;
  l.y = 4;
  l.z = 8;
  l.timestamp = 18;
  return l;
}

} // namespace

TEST(Inputs, ACloudsReturnsAndTheirTimesAfterTheStamp) {
  const double stamp = 1793500000.25;
  const auto data = packed({{1, 2, 3, stamp + 0.04}, {4, 5, 6, stamp - 0.001}});
  std::vector<Point> out;
  ASSERT_EQ(decode_cloud(packed(2), data, stamp, out), "");
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[1].x, 4.0f);
  // The difference taken in double: a float of the absolute stamps would lose
  // it.
  EXPECT_NEAR(out[0].t, 0.04f, 1e-6f);
  EXPECT_NEAR(out[1].t, -0.001f, 1e-6f);
  // Without a time field every return is at the stamp.
  CloudLayout untimed = packed(2);
  untimed.timestamp = -1;
  ASSERT_EQ(decode_cloud(untimed, data, stamp, out), "");
  EXPECT_EQ(out[0].t, 0.0f);
}

TEST(Inputs, ACloudWhoseLayoutDoesNotHoldIsRefused) {
  const auto data = packed({{1, 2, 3, 0}, {4, 5, 6, 0}});
  std::vector<Point> out;
  CloudLayout l = packed(2);
  l.timestamp = 20; // 20 + 8 > 26
  EXPECT_NE(decode_cloud(l, data, 0.0, out), "");
  l = packed(3); // more rows than the data
  EXPECT_NE(decode_cloud(l, data, 0.0, out), "");
  l = packed(2);
  l.z = -1;
  EXPECT_NE(decode_cloud(l, data, 0.0, out), "");
  l = packed(2);
  l.big_endian = true;
  EXPECT_NE(decode_cloud(l, data, 0.0, out), "");
  EXPECT_TRUE(out.empty());
  // Padded rows: each row read from its own start.
  l = packed(1);
  l.height = 2;
  l.row_step = 26 * 2;
  const auto padded =
      packed({{1, 0, 0, 0}, {9, 9, 9, 0}, {2, 0, 0, 0}, {9, 9, 9, 0}});
  ASSERT_EQ(decode_cloud(l, padded, 0.0, out), "");
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[1].x, 2.0f);
}

TEST(Inputs, GlimsStatusIsReadStrictly) {
  const std::string good =
      R"({"version":1,"session":42,"state":"tracking","revision":3,
    "pose_stamp":12.5,"correction_at":null,
    "pose":{"x":1,"y":2,"z":0.4,"qx":0,"qy":0,"qz":0.7071067811865476,"qw":0.7071067811865476}})";
  const auto s = parse_slam_status(good);
  ASSERT_TRUE(s);
  EXPECT_EQ(s->session, 42u);
  EXPECT_EQ(s->state, SlamState::Usable);
  EXPECT_EQ(s->pose_stamp, 12.5);
  EXPECT_NEAR(s->pose.q.yaw(), M_PI / 2, 1e-9);
  const auto with = [&](const std::string &from, const std::string &to) {
    std::string t = good;
    t.replace(t.find(from), from.size(), to);
    return parse_slam_status(t);
  };
  EXPECT_EQ(with("\"tracking\"", "\"acquiring\"")->state, SlamState::Usable);
  EXPECT_EQ(with("\"tracking\"", "\"corrupt\"")->state, SlamState::Doubtful);
  EXPECT_EQ(with("\"tracking\"", "\"reset\"")->state, SlamState::Ended);
  EXPECT_FALSE(with("\"tracking\"", "\"lost\""));
  EXPECT_FALSE(with("\"version\":1", "\"version\":\"1\""));
  EXPECT_FALSE(with("\"version\":1", "\"version\":null"));
  EXPECT_FALSE(with("\"session\":42", "\"session\":0"));
  EXPECT_FALSE(with("\"session\":42", "\"session\":4294967296"));
  EXPECT_FALSE(with("\"qw\":0.7071067811865476", "\"qw\":0.2"));
  EXPECT_FALSE(with("\"x\":1", "\"x\":\"1\""));
  EXPECT_FALSE(parse_slam_status("not json"));
  EXPECT_FALSE(parse_slam_status("[]"));
}

TEST(Inputs, TheCamerasAreTakenInTurnEachOnlyWithANewFrame) {
  const std::vector<double> newest = {10.0, 10.0, 9.0}, used = {10.0, 9.9, 9.0};
  EXPECT_EQ(next_camera(newest, used, 0), 1u); // camera 0 has nothing new
  EXPECT_EQ(next_camera(newest, used, 2), 1u);
  const std::vector<double> none = {10.0, 9.9, 9.0};
  EXPECT_FALSE(next_camera(none, none, 0));
  EXPECT_FALSE(next_camera(std::vector<double>{}, std::vector<double>{}, 0));
}
