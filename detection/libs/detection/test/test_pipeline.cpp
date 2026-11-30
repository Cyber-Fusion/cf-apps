#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "detection/pipeline.hpp"
#include "synthetic.hpp"

using namespace detection;

namespace {

Pose planar(double x, double y, double yaw) {
  return {{x, y, 0.47}, Quat::about_z(yaw)};
}

std::vector<Point> scene(const std::vector<std::pair<float, float>> &people) {
  std::vector<Point> cloud;
  synthetic::floor(cloud);
  for (const auto &[x, y] : people)
    synthetic::person(cloud, x, y);
  return cloud;
}

/// A frame of camera `camera` at Base's origin looking along `facing` (rad, 180
/// degrees wide), one box over each of `people` in Base, `px` the boxes'
/// pixels.
Frame boxed(std::uint32_t camera, double stamp, double facing,
            const std::vector<std::pair<double, double>> &people,
            std::array<float, 4> px = {300.0f, 200.0f, 420.0f, 900.0f}) {
  Frame f;
  f.camera_id = camera;
  f.stamp = stamp;
  f.image_w = 768;
  f.image_h = 1024;
  f.bearing_left = static_cast<float>(facing + M_PI / 2);
  f.bearing_right = static_cast<float>(facing - M_PI / 2);
  for (const auto &[x, y] : people) {
    const double a = std::atan2(y, x),
                 half = std::atan2(0.15, std::hypot(x, y));
    f.boxes[f.box_count++] = {px, 0.9f, static_cast<float>(a + half),
                              static_cast<float>(a - half)};
  }
  return f;
}

} // namespace

TEST(Pipeline, PublishesACameraNamedPersonInGlimsFrameWithItsSight) {
  Params params;
  params.mount = Pose{};
  Pipeline people(params, 100);
  EXPECT_EQ(people.health(0.0).state, Health::State::Suspended);
  people.engine(true);
  for (int k = 0; k <= 40; ++k) {
    const double t = k * 0.1;
    people.odom(t, planar(0.0, 0.0, 0.0));
    people.slam(t, 7, SlamState::Usable,
                planar(10.0, 0.0, M_PI / 2)); // Base at (10, 0), +y
    if (k >= 5)
      people.frame(boxed(1, t - 0.02, 0.0, {{3.0, 0.0}}), t);
    ASSERT_TRUE(people.step(t, scene({{3.0f, 0.0f}}), t).stepped);
  }
  people.odom(4.1, planar(0.0, 0.0, 0.0));
  people.slam(4.1, 7, SlamState::Usable, planar(10.0, 0.0, M_PI / 2));
  const auto &r = people.step(4.1, scene({{3.0f, 0.0f}}), 4.1);
  EXPECT_EQ(r.session, 100u);
  EXPECT_EQ(r.pose_session, 7u);
  ASSERT_EQ(r.people.size(), 1u);
  const Person &p = r.people[0];
  EXPECT_EQ(p.id, 1u);
  EXPECT_NEAR(p.position.x, 10.0, 0.1); // 3 m ahead of Base, which faces +y
  EXPECT_NEAR(p.position.y, 3.0, 0.1);
  EXPECT_NEAR(p.position.z, 0.0, 0.02); // the floor of glim_odom
  EXPECT_TRUE(p.velocity_valid);
  EXPECT_NEAR(std::hypot(p.velocity.x, p.velocity.y), 0.0, 0.1);
  ASSERT_TRUE(p.sight);
  EXPECT_EQ(p.sight->camera_id, 1u);
  EXPECT_EQ(people.health(4.1).state, Health::State::Ready);
  EXPECT_EQ(people.health(4.7).state, Health::State::Suspended);
  EXPECT_TRUE(people.health(4.7).faults & Health::kNoCloud);
}

TEST(Pipeline, ANewGlimSessionStartsANewPeopleSession) {
  Params params;
  params.mount = Pose{};
  Pipeline people(params, 5);
  for (int k = 0; k <= 20; ++k) {
    const double t = k * 0.1;
    people.odom(t, planar(0.0, 0.0, 0.0));
    people.slam(t, k < 10 ? 1 : 2, SlamState::Usable, planar(0.0, 0.0, 0.0));
    const auto &r = people.step(t, scene({{3.0f, 0.0f}}), t);
    EXPECT_EQ(r.session, k < 10 ? 5u : 6u) << k;
    EXPECT_EQ(r.pose_session, k < 10 ? 1u : 2u);
  }
}

TEST(Pipeline, ACloudWithNoPoseOrTooFewReturnsIsNoStepAndTheFaultSays) {
  Params params;
  params.mount = Pose{};
  Pipeline people(params, 1);
  people.engine(true);
  EXPECT_FALSE(people.step(1.0, scene({{3.0f, 0.0f}}), 1.0).stepped);
  Health h = people.health(1.0);
  EXPECT_EQ(h.state, Health::State::Suspended);
  EXPECT_TRUE(h.faults & Health::kNoPose);
  EXPECT_TRUE(h.faults & Health::kNoCamera);
  people.odom(1.1, planar(0.0, 0.0, 0.0));
  EXPECT_TRUE(people.step(1.1, scene({}), 1.1).stepped);
  EXPECT_EQ(people.health(1.1).faults, Health::kNoCamera);
  // An empty cloud refreshes nothing: past 0.5 s the step is stale and the
  // cloud missing.
  people.odom(1.7, planar(0.0, 0.0, 0.0));
  EXPECT_FALSE(people.step(1.7, {}, 1.7).stepped);
  h = people.health(1.7);
  EXPECT_EQ(h.state, Health::State::Suspended);
  EXPECT_TRUE(h.faults & Health::kNoCloud);
  people.engine(false);
  EXPECT_TRUE(people.health(1.7).faults & Health::kNoEngine);
}

TEST(Pipeline, NoCloudIsPlacedBeforeTheMountIsKnown) {
  Params params;
  Pipeline people(params, 1);
  people.engine(true);
  people.odom(1.0, planar(0.0, 0.0, 0.0));
  EXPECT_FALSE(people.step(1.0, scene({}), 1.0).stepped);
  EXPECT_TRUE(people.health(1.0).faults & Health::kNoCloud);
  people.mount(Pose{});
  people.odom(1.1, planar(0.0, 0.0, 0.0));
  EXPECT_TRUE(people.step(1.1, scene({}), 1.1).stepped);
}

TEST(Pipeline, PublishesTheNearest32) {
  Params params;
  params.mount = Pose{};
  Pipeline people(params, 1);
  // 18 people on a 3 m ring and 18 on a 6 m ring, every 20 degrees, offset
  // by 10.
  std::vector<std::pair<float, float>> ring;
  std::vector<std::pair<double, double>> front, back;
  for (int k = 0; k < 36; ++k) {
    const double r = k < 18 ? 3.0 : 6.0,
                 a = (k % 18) * M_PI / 9 + (k < 18 ? 0.0 : M_PI / 18);
    ring.push_back({static_cast<float>(r * std::cos(a)),
                    static_cast<float>(r * std::sin(a))});
    (std::cos(a) >= 0 ? front : back)
        .push_back({r * std::cos(a), r * std::sin(a)});
  }
  for (int k = 0; k <= 10; ++k) {
    const double t = k * 0.1;
    people.odom(t, planar(0.0, 0.0, 0.0));
    people.frame(boxed(1, t - 0.01, 0.0, front), t);
    people.frame(boxed(2, t - 0.01, M_PI, back), t);
    people.step(t, scene(ring), t);
  }
  people.odom(1.1, planar(0.0, 0.0, 0.0));
  const auto &r = people.step(1.1, scene(ring), 1.1);
  ASSERT_EQ(r.people.size(), Pipeline::kMaxPeople);
  int near = 0;
  for (const Person &p : r.people)
    near += std::hypot(p.position.x, p.position.y) < 4.0;
  EXPECT_EQ(near, 18);
}

TEST(Pipeline, AFrameReachesThePeopleWithoutWaitingForTheNextCloud) {
  Params params;
  params.mount = Pose{};
  Pipeline people(params, 1);
  people.engine(true);
  // Clouds alone first: a confirmed track, nobody named.
  for (int k = 0; k <= 10; ++k) {
    const double t = k * 0.1;
    people.odom(t, planar(0.0, 0.0, 0.0));
    EXPECT_TRUE(people.step(t, scene({{3.0f, 0.0f}}), t).people.empty());
  }
  people.odom(1.1, planar(0.0, 0.0, 0.0));
  // Two frames between clouds name it at once, at the last cloud's stamp.
  people.frame(boxed(1, 1.02, 0.0, {{3.0, 0.0}}), 1.03);
  EXPECT_TRUE(
      people.apply_frames(1.03).people.empty()); // one frame is not a name
  people.frame(boxed(1, 1.05, 0.0, {{3.0, 0.0}}), 1.06);
  const auto &r = people.apply_frames(1.06);
  ASSERT_TRUE(r.stepped);
  EXPECT_EQ(r.stamp, 1.0);
  ASSERT_EQ(r.people.size(), 1u);
  EXPECT_EQ(r.people[0].sight->stamp, 1.05);
  // Nothing pending, or no cloud lately: nothing to publish.
  EXPECT_FALSE(people.apply_frames(1.07).stepped);
  people.frame(boxed(1, 1.6, 0.0, {{3.0, 0.0}}), 1.6);
  EXPECT_FALSE(people.apply_frames(1.6).stepped);
}
