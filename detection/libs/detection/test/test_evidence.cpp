#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "detection/evidence.hpp"
#include "synthetic.hpp"

using namespace detection;

namespace {

/// A frame of camera 1 at (ox, oy) in Base looking +x (90 degrees wide), at
/// `stamp`.
Frame frame(double stamp, double ox = 0.0, double oy = 0.0) {
  Frame f;
  f.camera_id = 1;
  f.stamp = stamp;
  f.image_w = 768;
  f.image_h = 1024;
  f.origin_x = ox;
  f.origin_y = oy;
  f.bearing_left = static_cast<float>(M_PI / 4);
  f.bearing_right = static_cast<float>(-M_PI / 4);
  return f;
}

/// A box over the bearing of (x, y) in Base seen from the frame's origin,
/// `half` rad either side.
void box_at(Frame &f, double x, double y, double half = 0.05,
            std::array<float, 4> px = {100.0f, 100.0f, 200.0f, 600.0f}) {
  const double a = std::atan2(y - f.origin_y, x - f.origin_x);
  Box &b = f.boxes[f.box_count++];
  b.box = px;
  b.score = 0.9f;
  b.bearing_left = static_cast<float>(a + half);
  b.bearing_right = static_cast<float>(a - half);
}

} // namespace

TEST(Evidence, NamesATrackAfterTwoFramesAndCountsAFrameOnce) {
  Params params;
  Evidence evidence(params);
  std::vector<Track> tracks = {synthetic::track(1, 3.0, 0.5, 1.0, 0, -1e9)};
  Frame f = frame(1.0);
  box_at(f, 3.0, 0.5);
  evidence.apply(f, tracks, 1.0, Pose{});
  evidence.apply(f, tracks, 1.0, Pose{}); // the same frame again
  EXPECT_EQ(tracks[0].named_frames, 1u);
  EXPECT_FALSE(tracks[0].named(params));
  Frame g = frame(1.1);
  box_at(g, 3.0, 0.5);
  evidence.apply(g, tracks, 1.0, Pose{});
  EXPECT_TRUE(tracks[0].named(params));
  ASSERT_TRUE(tracks[0].sight);
  EXPECT_EQ(tracks[0].sight->stamp, 1.1);
  EXPECT_EQ(tracks[0].sight->image_h, 1024u);
}

TEST(Evidence, OneBoxNamesOneTrackTheNearestAndTwoBoxesNameTwoApart) {
  Params params;
  Evidence evidence(params);
  // Two tracks on one bearing, 2 and 4 m out (a child in front of an adult).
  std::vector<Track> tracks = {synthetic::track(1, 4.0, 0.0, 1.0, 0, -1e9),
                               synthetic::track(2, 2.0, 0.0, 1.0, 0, -1e9)};
  Frame f = frame(1.0);
  box_at(f, 1.0, 0.0);
  evidence.apply(f, tracks, 1.0, Pose{});
  EXPECT_EQ(tracks[0].named_frames, 0u);
  EXPECT_EQ(tracks[1].named_frames, 1u);
  // Two boxes, the child's mostly inside the adult's, but 2 m apart in range:
  // two people.
  Frame g = frame(1.1);
  box_at(g, 1.0, 0.0, 0.05, {100.0f, 100.0f, 300.0f, 900.0f});
  box_at(g, 1.0, 0.0, 0.02, {150.0f, 500.0f, 250.0f, 900.0f});
  evidence.apply(g, tracks, 1.0, Pose{});
  EXPECT_EQ(tracks[0].named_frames, 1u);
  EXPECT_EQ(tracks[1].named_frames, 2u);
  EXPECT_TRUE(tracks[0].boxed.apart(tracks[1].boxed));
}

TEST(Evidence, NestedBoxesAtOneRangeAreOnePersonAndBoxNothingApart) {
  Params params;
  Evidence evidence(params);
  // Two tracks 0.2 m apart across the bearing, at one range: one person's two
  // fragments.
  std::vector<Track> tracks = {synthetic::track(1, 3.0, 0.1, 1.0, 0, -1e9),
                               synthetic::track(2, 3.0, -0.1, 1.0, 0, -1e9)};
  Frame f = frame(1.0);
  box_at(f, 3.0, 0.1, 0.04, {100.0f, 100.0f, 300.0f, 900.0f});
  box_at(f, 3.0, -0.1, 0.04, {120.0f, 120.0f, 290.0f, 880.0f});
  evidence.apply(f, tracks, 1.0, Pose{});
  EXPECT_EQ(tracks[0].named_frames, 1u);
  EXPECT_EQ(tracks[1].named_frames, 1u);
  EXPECT_FALSE(tracks[0].boxed.apart(tracks[1].boxed));
}

TEST(Evidence, TheSameBoxRuleNeverChainsPastItsRange) {
  Params params;
  Evidence evidence(params);
  // Three nested boxes on one bearing at 2.0, 2.2 and 2.4 m: the first two are
  // one person, the second and third too, but the first and third are 0.4 m
  // apart in range: two people.
  std::vector<Track> tracks = {synthetic::track(1, 2.0, 0.0, 1.0, 0, -1e9),
                               synthetic::track(2, 2.2, 0.0, 1.0, 0, -1e9),
                               synthetic::track(3, 2.4, 0.0, 1.0, 0, -1e9)};
  Frame f = frame(1.0);
  box_at(f, 1.0, 0.0, 0.03, {100.0f, 100.0f, 300.0f, 900.0f});
  box_at(f, 1.0, 0.0, 0.03, {110.0f, 110.0f, 290.0f, 890.0f});
  box_at(f, 1.0, 0.0, 0.03, {120.0f, 120.0f, 280.0f, 880.0f});
  evidence.apply(f, tracks, 1.0, Pose{});
  EXPECT_FALSE(tracks[0].boxed.apart(tracks[1].boxed));
  EXPECT_TRUE(tracks[0].boxed.apart(tracks[2].boxed));
}

TEST(Evidence, AGroupIsOnePersonPairwiseWhateverTheBoxOrder) {
  Params params;
  Evidence evidence(params);
  // A narrow box first at 2.2 m, then two enclosing boxes at 2.0 and 2.4 m:
  // each enclosing box is one person with the narrow one, but not with each
  // other.
  std::vector<Track> tracks = {synthetic::track(1, 2.2, 0.0, 1.0, 0, -1e9),
                               synthetic::track(2, 2.0, 0.15, 1.0, 0, -1e9),
                               synthetic::track(3, 2.4, -0.15, 1.0, 0, -1e9)};
  Frame f = frame(1.0);
  box_at(f, 2.2, 0.0, 0.02, {180.0f, 100.0f, 220.0f, 900.0f});
  box_at(f, 2.0, 0.15, 0.02, {100.0f, 100.0f, 300.0f, 900.0f});
  box_at(f, 2.4, -0.15, 0.02, {110.0f, 100.0f, 290.0f, 900.0f});
  evidence.apply(f, tracks, 1.0, Pose{});
  EXPECT_FALSE(tracks[0].boxed.apart(tracks[1].boxed));
  EXPECT_TRUE(tracks[1].boxed.apart(tracks[2].boxed));
}

TEST(Evidence, JudgesAtTheFramesStampWithTheRobotsPoseThen) {
  Params params;
  Evidence evidence(params);
  // The track walks +x at 2 m/s across the bearing; the frame is 0.5 s older
  // than the tracks. Base then was turned 90 degrees left, so straight ahead in
  // Base then was +y here: the person was at (0, 3) then, at (1, 3) now.
  std::vector<Track> tracks = {synthetic::track(1, 1.0, 3.0, 2.0, 0, -1e9)};
  tracks[0].x[2] = 2.0;
  Frame f = frame(1.5);
  box_at(f, 3.0, 0.0, 0.03);
  evidence.apply(f, tracks, 2.0,
                 Pose{{0.0, 0.0, 0.0}, Quat::about_z(M_PI / 2)});
  EXPECT_EQ(tracks[0].named_frames, 1u);
  // Predicted the wrong way (to (1.8, 3) at 1.6 s), it lies 31 degrees off the
  // box.
  tracks[0].x[2] = -2.0;
  Frame g = frame(1.6);
  box_at(g, 3.0, 0.0, 0.03);
  evidence.apply(g, tracks, 2.0,
                 Pose{{0.0, 0.0, 0.0}, Quat::about_z(M_PI / 2)});
  EXPECT_EQ(tracks[0].named_frames, 1u);
}

TEST(Evidence, MeasuresBearingsFromTheCameraAndAcrossTheBackOfTheRobot) {
  Params params;
  Evidence evidence(params);
  // A camera 0.3 m forward, 0.2 m left: a person 1 m ahead of Base, 0.2 m
  // right, is 30 degrees right of it (11 from Base's origin, outside the box).
  std::vector<Track> tracks = {synthetic::track(1, 1.0, -0.2, 1.0, 0, -1e9)};
  Frame f = frame(1.0, 0.3, 0.2);
  box_at(f, 1.0, -0.2, 0.03);
  evidence.apply(f, tracks, 1.0, Pose{});
  EXPECT_EQ(tracks[0].named_frames, 1u);
  // A rear camera whose field crosses +-pi: a person straight behind, boxed
  // from 170 to -170 degrees.
  std::vector<Track> behind = {synthetic::track(2, -3.0, 0.0, 1.0, 0, -1e9)};
  Frame rear = frame(1.0);
  rear.bearing_left = static_cast<float>(-3 * M_PI / 4);
  rear.bearing_right = static_cast<float>(3 * M_PI / 4);
  rear.boxes[0] = {{1, 2, 3, 4},
                   0.9f,
                   static_cast<float>(-170 * M_PI / 180),
                   static_cast<float>(170 * M_PI / 180)};
  rear.box_count = 1;
  evidence.apply(rear, behind, 1.0, Pose{});
  EXPECT_EQ(behind[0].named_frames, 1u);
}

TEST(Evidence, FourFramesLookingWithoutABoxTakeTheNameAway) {
  Params params;
  Evidence evidence(params);
  std::vector<Track> tracks = {
      synthetic::track(1, 3.0, 0.0, 1.0, 5, 1.0),
      synthetic::track(2, 9.0, 0.0, 1.0, 5, 1.0)}; // 9 m: too far to judge
  for (int k = 0; k < 3; ++k)
    evidence.apply(frame(1.0 + 0.1 * k), tracks, 1.0, Pose{});
  EXPECT_TRUE(tracks[0].named(params));
  // A box over it resets the count.
  Frame boxed = frame(1.3);
  box_at(boxed, 3.0, 0.0);
  evidence.apply(boxed, tracks, 1.0, Pose{});
  EXPECT_EQ(tracks[0].unboxed, 0u);
  for (int k = 0; k < 4; ++k)
    evidence.apply(frame(1.4 + 0.1 * k), tracks, 1.0, Pose{});
  EXPECT_FALSE(tracks[0].named(params));
  EXPECT_TRUE(tracks[1].named(params));
}

TEST(Evidence, AFrameOfUnknownCoverageNamesButNeverUnnames) {
  Params params;
  Evidence evidence(params);
  std::vector<Track> tracks = {synthetic::track(1, 3.0, 0.0, 1.0, 5, 1.0),
                               synthetic::track(2, 3.0, 2.0, 1.0, 0, -1e9)};
  for (int k = 0; k < 6; ++k) {
    Frame f = frame(1.0 + 0.1 * k);
    f.bearing_left = f.bearing_right = std::numeric_limits<float>::quiet_NaN();
    box_at(f, 3.0, 2.0);
    evidence.apply(f, tracks, 1.0, Pose{});
  }
  EXPECT_TRUE(tracks[0].named(params)); // never boxed, never unnamed
  EXPECT_EQ(tracks[0].unboxed, 0u);
  EXPECT_TRUE(tracks[1].named(params));
}

TEST(Evidence, ABoxNamesNoTrackFartherThanItsFeetAllow) {
  Params params;
  Evidence evidence(params);
  // The camera 0.47 m over the floor (tracks on the floor at z = 0).
  const auto depression = [](double range) {
    return static_cast<float>(std::atan2(0.47, range));
  };
  // A column 4 m out behind an untracked person whose feet say 1.5 m.
  std::vector<Track> tracks = {synthetic::track(1, 4.0, 0.0, 1.0, 0, -1e9)};
  Frame f = frame(1.0);
  f.origin_z = 0.47;
  box_at(f, 1.5, 0.0);
  f.boxes[0].foot_depression = depression(1.5);
  evidence.apply(f, tracks, 1.0, Pose{});
  EXPECT_EQ(tracks[0].named_frames, 0u);
  // Feet at 4 m name it.
  Frame g = frame(1.1);
  g.origin_z = 0.47;
  box_at(g, 4.0, 0.0);
  g.boxes[0].foot_depression = depression(4.2);
  evidence.apply(g, tracks, 1.0, Pose{});
  EXPECT_EQ(tracks[0].named_frames, 1u);
  // Feet hidden (the box ends higher, farther than the person): a nearer track
  // is still named.
  std::vector<Track> near = {synthetic::track(2, 1.5, 0.0, 1.0, 0, -1e9)};
  Frame h = frame(1.2);
  h.origin_z = 0.47;
  box_at(h, 1.5, 0.0);
  h.boxes[0].foot_depression = depression(4.0);
  evidence.apply(h, near, 1.0, Pose{});
  EXPECT_EQ(near[0].named_frames, 1u);
}

TEST(Evidence, ABodyTheImageCutsNamesOnlyANearTrack) {
  Params params;
  Evidence evidence(params);
  // The camera 0.47 m over the floor (tracks on the floor at z = 0), its frame
  // 90 degrees wide; a person beside it fills the view, their box the image's
  // full width and cut by its top (as camera 2's [0, 0, 768, 627] of 1
  // November), its bottom at a ray that would put feet 5.5 m out.
  const auto depression = [](double range) {
    return static_cast<float>(std::atan2(0.47, range));
  };
  const auto filling = [&](double stamp, double x) {
    Frame f = frame(stamp);
    f.origin_z = 0.47;
    box_at(f, x, 0.0, M_PI / 4, {0.0f, 0.0f, 768.0f, 627.0f});
    f.boxes[0].foot_depression = depression(5.5);
    f.boxes[0].top_elevation = static_cast<float>(40.0 * M_PI / 180.0);
    return f;
  };
  // A still column 5.5 m out under it: never named.
  std::vector<Track> far = {synthetic::track(1, 5.5, 0.0, 1.0, 0, -1e9)};
  evidence.apply(filling(1.0, 5.5), far, 1.0, Pose{});
  EXPECT_EQ(far[0].named_frames, 0u);
  // The person beside the camera, 0.8 m out: named.
  std::vector<Track> near = {synthetic::track(2, 0.8, 0.0, 1.0, 0, -1e9)};
  evidence.apply(filling(1.1, 0.8), near, 1.0, Pose{});
  EXPECT_EQ(near[0].named_frames, 1u);
  // Cut by the top alone (not spanning the view), 40 degrees up: a person at
  // most 2.2 m tall rises above that ray within (2.2 - 0.47) / tan 40 = 2.06 m
  // of the head, 2.56 m of the floor point (the head half a body nearer).
  const auto topped = [&](double stamp, double x) {
    Frame f = frame(stamp);
    f.origin_z = 0.47;
    box_at(f, x, 0.0, 0.2, {200.0f, 0.0f, 500.0f, 900.0f});
    f.boxes[0].foot_depression = depression(x + 1.0); // feet hidden lower
    f.boxes[0].top_elevation = static_cast<float>(40.0 * M_PI / 180.0);
    return f;
  };
  std::vector<Track> at3 = {synthetic::track(3, 3.0, 0.0, 1.0, 0, -1e9)};
  evidence.apply(topped(1.2, 3.0), at3, 1.0, Pose{});
  EXPECT_EQ(at3[0].named_frames, 0u);
  std::vector<Track> at19 = {synthetic::track(4, 1.9, 0.0, 1.0, 0, -1e9)};
  evidence.apply(topped(1.3, 1.9), at19, 1.0, Pose{});
  EXPECT_EQ(at19[0].named_frames, 1u);
  // Spanning the view alone (its top inside the image): no farther than a
  // 2 m body fills its 90 degrees at, 1 m.
  const auto wide = [&](double stamp, double x) {
    Frame f = frame(stamp);
    f.origin_z = 0.47;
    box_at(f, x, 0.0, M_PI / 4, {0.0f, 300.0f, 768.0f, 1000.0f});
    f.boxes[0].foot_depression = depression(x + 1.0);
    f.boxes[0].top_elevation = 0.1f;
    return f;
  };
  std::vector<Track> at15 = {synthetic::track(5, 1.5, 0.0, 1.0, 0, -1e9)};
  evidence.apply(wide(1.4, 1.5), at15, 1.0, Pose{});
  EXPECT_EQ(at15[0].named_frames, 0u);
  std::vector<Track> at09 = {synthetic::track(6, 0.9, 0.0, 1.0, 0, -1e9)};
  evidence.apply(wide(1.5, 0.9), at09, 1.0, Pose{});
  EXPECT_EQ(at09[0].named_frames, 1u);
  // Any box is so: one 50 degrees wide inside the image (camera 2's
  // [0, 0, 640, 680] at 213 s of the venue walk) is a body within 2.14 m.
  const auto broad = [&](double stamp, double x) {
    Frame f = frame(stamp);
    f.origin_z = 0.47;
    box_at(f, x, 0.0, 25.0 * M_PI / 180.0, {50.0f, 300.0f, 690.0f, 1000.0f});
    return f;
  };
  std::vector<Track> at26 = {synthetic::track(7, 2.6, 0.0, 1.0, 0, -1e9)};
  evidence.apply(broad(1.6, 2.6), at26, 1.0, Pose{});
  EXPECT_EQ(at26[0].named_frames, 0u);
  std::vector<Track> at20 = {synthetic::track(8, 2.0, 0.0, 1.0, 0, -1e9)};
  evidence.apply(broad(1.7, 2.0), at20, 1.0, Pose{});
  EXPECT_EQ(at20[0].named_frames, 1u);
}

TEST(Evidence, ABodyCutByTheTopIsJudgedLevelWhateverBasesTilt) {
  Params params;
  Evidence evidence(params);
  // Base 0.47 m over the floor (z = 0 in the people frame), pitched 10 degrees
  // nose down; the camera at Base's origin, its image's top 42 degrees up in
  // Base, so 32 up level. A person 2.1 m tall standing 2.55 m out overtops it
  // (their head at 32.6 degrees): their box is cut by the top, and names them.
  const Pose tilted{{0.0, 0.0, 0.47}, Quat::about_y(10.0 * M_PI / 180.0)};
  const auto cut = [&](double stamp, double x) {
    Frame f = frame(stamp);
    f.origin_z = 0.0;
    box_at(f, x, 0.0, 0.1, {300.0f, 0.0f, 500.0f, 700.0f});
    f.boxes[0].top_elevation = static_cast<float>(42.0 * M_PI / 180.0);
    return f;
  };
  std::vector<Track> person = {synthetic::track(1, 2.55, 0.0, 1.0, 0, -1e9)};
  evidence.apply(cut(1.0, 2.55), person, 1.0, tilted);
  EXPECT_EQ(person[0].named_frames, 1u);
  // A column 5.5 m out under the same box: the ray passes 3.6 m over its floor
  // there, beyond anyone's top.
  std::vector<Track> column = {synthetic::track(2, 5.5, 0.0, 1.0, 0, -1e9)};
  evidence.apply(cut(1.1, 5.5), column, 1.0, tilted);
  EXPECT_EQ(column[0].named_frames, 0u);
}

TEST(Evidence, AHeadBoxedAgainNamesNoColumnFartherOn_Run1106At457_9) {
  Params params;
  // A box seen from the camera at `origin_z` in Base, Base at `base` in the
  // people frame: its bearing and bottom from the floor point `feet` (or any
  // point its bottom's ray passes), its top's ray through `top`.
  const auto boxed = [](Frame &f, const Pose &base, Vec3 bottom, Vec3 top,
                        double half, std::array<float, 4> px) {
    const Pose to_base = base.inverse();
    const auto ray = [&](Vec3 p) {
      const Vec3 b = to_base.apply(p);
      return Vec3{b.x - f.origin_x, b.y - f.origin_y, b.z - f.origin_z};
    };
    const Vec3 lo = ray(bottom), hi = ray(top);
    const double a = std::atan2(lo.y, lo.x);
    Box &x = f.boxes[f.box_count++];
    x.box = px;
    x.score = 0.9f;
    x.bearing_left = static_cast<float>(a + half);
    x.bearing_right = static_cast<float>(a - half);
    x.foot_depression =
        static_cast<float>(std::atan2(-lo.z, std::hypot(lo.x, lo.y)));
    x.top_elevation =
        static_cast<float>(std::atan2(hi.z, std::hypot(hi.x, hi.y)));
  };
  // The robot level with the camera 0.47 m up in Base; Base 0.47 m over the
  // floor with the camera at its height (from review: Base's z is not the camera's
  // height over the floor); and that Base pitched 5 degrees nose down (from review:
  // the rays are judged level).
  const double eye = 0.47;
  const std::array<std::pair<Pose, double>, 3> robots = {{
      {Pose{}, eye},
      {Pose{{0.0, 0.0, eye}, Quat{}}, 0.0},
      {Pose{{0.0, 0.0, eye}, Quat::about_y(5.0 * M_PI / 180.0)}, 0.0},
  }};
  for (const auto &[base, origin_z] : robots) {
    // From a recorded walk, camera 1: a woman behind a desk boxed
    // twice, her body to the floor (4.7 m) and her head again, the head's box
    // inside the body's with its top. The head's bottom ray meets the floor 9 m
    // out, where a body reaching its top would be 2.6 m tall: no whole person.
    // It named a column 7.9 m out on her bearing, a second person.
    Evidence evidence(params);
    std::vector<Track> tracks = {
        synthetic::track(1, 4.7, -0.3, 1.0, 0, -1e9),
        synthetic::track(2, 7.9, -0.3 * 7.9 / 4.7, 1.0, 0, -1e9)};
    Frame f = frame(1.0);
    f.origin_z = origin_z;
    boxed(f, base, {4.7, -0.3, 0.0}, {4.7, -0.3, 1.6}, 0.04,
          {380.0f, 361.0f, 448.0f, 522.0f});
    boxed(f, base, {4.7, -0.3, eye - 4.7 * eye / 9.0}, {4.7, -0.3, 1.6}, 0.02,
          {382.0f, 361.0f, 418.0f, 413.0f});
    evidence.apply(f, tracks, 1.0, base);
    EXPECT_EQ(tracks[0].named_frames, 1u);
    EXPECT_EQ(tracks[1].named_frames, 0u);
    // Another person inside a box still names their own track: a child in
    // front (lower top), and (a case from review) a 1.7 m adult 5.5 m out behind a
    // 1 m child 2 m out, the adult's box inside the child's with about its top.
    for (const auto &[inner, top] :
         {std::pair{std::array<float, 4>{370.0f, 470.0f, 410.0f, 620.0f}, 1.0},
          std::pair{std::array<float, 4>{388.55f, 400.18f, 434.0f, 554.73f},
                    1.7}}) {
      Evidence fresh(params);
      std::vector<Track> two = {synthetic::track(3, 2.0, -0.1, 1.0, 0, -1e9),
                                synthetic::track(4, 5.5, -0.3, 1.0, 0, -1e9)};
      Frame g = frame(1.1);
      g.origin_z = origin_z;
      boxed(g, base, {2.0, -0.1, 0.0}, {2.0, -0.1, 1.0}, 0.06,
            {346.5f, 379.5f, 421.5f, 629.5f});
      boxed(g, base, {5.5, -0.3, 0.0}, {5.5, -0.3, top}, 0.03, inner);
      fresh.apply(g, two, 1.0, base);
      EXPECT_EQ(two[0].named_frames, 1u);
      EXPECT_EQ(two[1].named_frames, 1u);
    }
  }
}

TEST(Evidence, ABoxCutByTheImagesTopSharesNoHead) {
  Params params;
  Evidence evidence(params);
  // A case from review: the enclosing box cut by the image's top (a body filling the
  // frame), a box inside it near its top: its top is the image's edge, no head
  // shared; the inner box still names its own track.
  const double eye = 0.47;
  std::vector<Track> tracks = {synthetic::track(1, 1.2, 0.0, 1.0, 0, -1e9),
                               synthetic::track(2, 6.0, 0.0, 1.0, 0, -1e9)};
  Frame f = frame(1.0);
  f.origin_z = eye;
  box_at(f, 1.2, 0.0, 0.2, {50.0f, 0.0f, 250.0f, 900.0f});
  f.boxes[0].foot_depression = static_cast<float>(std::atan2(eye, 1.2));
  box_at(f, 6.0, 0.0, 0.03, {100.0f, 50.0f, 180.0f, 350.0f});
  f.boxes[1].foot_depression = static_cast<float>(std::atan2(eye, 9.0));
  f.boxes[1].top_elevation = static_cast<float>(std::atan2(1.6 - eye, 4.0));
  evidence.apply(f, tracks, 1.0, Pose{});
  EXPECT_EQ(tracks[1].named_frames, 1u);
}

TEST(Evidence, AColumnBehindAPersonLosesItsNameTheirBoxCannotBeIt_V2b345) {
  Params params;
  Evidence evidence(params);
  // From a recorded walk: two people in front (1.3 m), an
  // empty office chair 4.4 m out right behind them, named while someone sat in
  // it. Their boxes span its bearing, but their feet are 1.3 m out: no box that
  // could be the chair, so it loses its name; the person keeps theirs.
  const double eye = 0.47;
  const auto depression = [&](double range) {
    return static_cast<float>(std::atan2(eye, range));
  };
  std::vector<Track> tracks = {synthetic::track(1, 1.3, 0.0, 1.0, 5, 1.0),
                               synthetic::track(2, 4.4, -0.05, 1.0, 5, 1.0)};
  for (int k = 0; k < 4; ++k) {
    Frame f = frame(1.1 + 0.1 * k);
    f.origin_z = eye;
    box_at(f, 1.3, 0.0, 0.2);
    f.boxes[0].foot_depression = depression(1.3);
    evidence.apply(f, tracks, 1.0, Pose{});
  }
  EXPECT_TRUE(tracks[0].named(params));
  EXPECT_FALSE(tracks[1].named(params));
  // A box whose feet are unknown still keeps what it spans named.
  std::vector<Track> unknown = {synthetic::track(3, 1.3, 0.0, 1.0, 5, 1.0),
                                synthetic::track(4, 4.4, -0.05, 1.0, 5, 1.0)};
  for (int k = 0; k < 4; ++k) {
    Frame f = frame(1.1 + 0.1 * k);
    box_at(f, 1.3, 0.0, 0.2);
    evidence.apply(f, unknown, 1.0, Pose{});
  }
  EXPECT_TRUE(unknown[1].named(params));
}

TEST(Evidence, AColumnBeyondFiveMetresLosesItsNameToo_Crowd210) {
  Params params;
  Evidence evidence(params);
  // From a crowd test: a stack of clear storage boxes 6.6 m
  // out, named once by a box of the people behind it, held for named_within:
  // frames looking at it with no box now take its name, as far as boxes name.
  std::vector<Track> tracks = {synthetic::track(1, 6.6, 0.0, 1.0, 5, 1.0)};
  for (int k = 0; k < 4; ++k)
    evidence.apply(frame(1.1 + 0.1 * k), tracks, 1.0, Pose{});
  EXPECT_FALSE(tracks[0].named(params));
}
