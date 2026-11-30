#include <gtest/gtest.h>

#include "detection/assignment.hpp"
#include "detection/geometry.hpp"
#include "detection/pose_source.hpp"

using namespace detection;

namespace {
Pose planar(double x, double y, double yaw) {
  return {{x, y, 0.0}, Quat::about_z(yaw)};
}
} // namespace

TEST(Geometry, ComposesInvertsAndInterpolates) {
  const Pose a = planar(1.0, 2.0, 0.5), b = planar(-0.5, 0.25, -1.0);
  const Pose ab = a * b;
  const Vec3 p = ab.apply({0.3, 0.4, 0.1}),
             q = a.apply(b.apply({0.3, 0.4, 0.1}));
  EXPECT_NEAR(p.x, q.x, 1e-12);
  EXPECT_NEAR(p.y, q.y, 1e-12);
  EXPECT_NEAR(ab.q.yaw(), -0.5, 1e-12);
  const Vec3 back = (a.inverse() * a).apply({1.0, 1.0, 1.0});
  EXPECT_NEAR(back.x, 1.0, 1e-12);
  EXPECT_NEAR(back.z, 1.0, 1e-12);
  const Pose mid = interpolate(planar(0, 0, 3.0), planar(2, 0, -3.0), 0.5);
  EXPECT_NEAR(mid.t.x, 1.0, 1e-12);
  // The short way round: from 3 to -3 rad passes through pi, not 0.
  EXPECT_NEAR(std::abs(mid.q.yaw()), M_PI, 1e-9);
  EXPECT_NEAR(angle_diff(-3.0, 3.0), 2.0 * M_PI - 6.0, 1e-12);
}

TEST(PoseHistory, InterpolatesHoldsBrieflyAndDropsReorderedSamples) {
  PoseHistory h;
  EXPECT_FALSE(h.at(0.0, 0.1));
  h.push(1.0, planar(0, 0, 0));
  h.push(2.0, planar(1, 0, 0));
  h.push(1.5, planar(9, 9, 0)); // reordered: dropped
  EXPECT_NEAR(h.at(1.25, 0.1)->t.x, 0.25, 1e-12);
  EXPECT_NEAR(h.at(2.05, 0.1)->t.x, 1.0, 1e-12);
  EXPECT_FALSE(h.at(2.2, 0.1));
  EXPECT_FALSE(h.at(0.9, 0.1));
  // The ring keeps the newest 512.
  for (int k = 0; k < 600; ++k)
    h.push(3.0 + k * 0.01, planar(k, 0, 0));
  EXPECT_FALSE(h.at(3.5, 0.1));
  EXPECT_NEAR(h.at(3.0 + 599 * 0.01, 0.0)->t.x, 599.0, 1e-9);
}

TEST(PoseSource, CarriesGlimsPoseByTheEstimatorsMotionAndFallsBackToOdom) {
  Params params;
  PoseSource source(params);
  EXPECT_FALSE(source.at(1.0));
  for (int k = 0; k <= 30;
       ++k) // the estimator walks +x at 1 m/s, its odom drifted 5 m away
    source.odom(k * 0.1, planar(5.0 + k * 0.1, 0.0, 0.0));
  auto at = source.at(1.0);
  ASSERT_TRUE(at);
  EXPECT_EQ(at->pose_session, 0u);
  EXPECT_NEAR(at->base.t.x, 6.0, 1e-9);
  // GLIM says Base was at (0, 2) facing +y at 1.0 s; at 1.5 s it has walked 0.5
  // m along +y.
  source.slam(1.0, 42, SlamState::Usable, planar(0.0, 2.0, M_PI / 2));
  at = source.at(1.5);
  ASSERT_TRUE(at);
  EXPECT_EQ(at->pose_session, 42u);
  EXPECT_NEAR(at->base.t.x, 0.0, 1e-9);
  EXPECT_NEAR(at->base.t.y, 2.5, 1e-9);
  // An unusable status (corrupt) changes nothing; past the carry the estimator
  // alone.
  source.slam(1.2, 42, SlamState::Doubtful, planar(9.0, 9.0, 0.0));
  EXPECT_NEAR(source.at(1.5)->base.t.y, 2.5, 1e-9);
  EXPECT_EQ(source.at(2.5)->pose_session, 0u);
  // A new session's pose replaces the old one's.
  source.slam(2.4, 43, SlamState::Usable, planar(1.0, 1.0, 0.0));
  EXPECT_EQ(source.at(2.5)->pose_session, 43u);
  // GLIM resets: the session ends at once, not after the carry.
  source.slam(2.45, 43, SlamState::Ended, planar(1.0, 1.0, 0.0));
  EXPECT_EQ(source.at(2.5)->pose_session, 0u);
  // A new session that is not usable yet ends the old one too.
  source.slam(2.5, 44, SlamState::Usable, planar(1.0, 1.0, 0.0));
  EXPECT_EQ(source.at(2.6)->pose_session, 44u);
  source.slam(2.55, 45, SlamState::Doubtful, planar(1.0, 1.0, 0.0));
  EXPECT_EQ(source.at(2.6)->pose_session, 0u);
}

TEST(Assignment, FindsTheCheapestOneToOneAndRespectsForbiddenPairs) {
  Assignment a;
  auto &c = a.costs(3, 2);
  // Row 0 is cheapest on column 0, but row 1 can only take column 0.
  c = {1.0,
       2.0,
       0.5,
       Assignment::kNoMatch,
       Assignment::kNoMatch,
       Assignment::kNoMatch};
  const auto &m = a.solve();
  EXPECT_EQ(m[0], 1);
  EXPECT_EQ(m[1], 0);
  EXPECT_EQ(m[2], -1);
  a.costs(0, 4);
  EXPECT_TRUE(a.solve().empty());
}
