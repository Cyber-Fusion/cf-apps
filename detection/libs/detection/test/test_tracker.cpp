#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>

#include "detection/evidence.hpp"
#include "detection/tracker.hpp"
#include "synthetic.hpp"

using namespace detection;

namespace {

/// Runs `scans` clouds at 10 Hz from a standing robot; `scene(k, cloud)` adds
/// what scan k holds.
template <typename Scene>
void run(Tracker &tracker, Segmenter &seg, int scans, Scene scene,
         double t0 = 0.0) {
  for (int k = 0; k < scans; ++k) {
    std::vector<Point> cloud;
    synthetic::floor(cloud);
    scene(k, cloud);
    seg.load(cloud, Pose{}, 0.0);
    seg.bin();
    tracker.associate(t0 + k * 0.1, Pose{}, seg.blobs(Pose{}), seg);
    tracker.settle(Pose{}, seg);
  }
}

} // namespace

TEST(Tracker, ConfirmsAWalkingPersonAfterThreeScansAndFollowsThemWithOneId) {
  Params params;
  Segmenter seg(params);
  Tracker tracker(params);
  run(tracker, seg, 2,
      [](int k, auto &c) { synthetic::person(c, 3.0f, -1.0f + 0.1f * k); });
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_FALSE(tracker.tracks()[0].confirmed);
  run(
      tracker, seg, 28,
      [](int k, auto &c) { synthetic::person(c, 3.0f, -0.8f + 0.1f * k); },
      0.2);
  ASSERT_EQ(tracker.tracks().size(), 1u);
  const Track &t = tracker.tracks()[0];
  EXPECT_TRUE(t.confirmed);
  EXPECT_EQ(t.id, 1u);
  EXPECT_NEAR(t.x[1], -0.8 + 2.7, 0.15);
  EXPECT_NEAR(t.x[3], 1.0, 0.25); // 1 m/s along +y
  EXPECT_NEAR(t.z, -synthetic::kBaseHeight, 0.02);
}

TEST(Tracker, DropsATrackWhoseEmptyFloorTheLidarSeesButNotOneItCannotSee) {
  Params params;
  Segmenter seg(params);
  for (const bool floor_seen : {true, false}) {
    Tracker tracker(params);
    run(tracker, seg, 10,
        [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); });
    ASSERT_EQ(tracker.tracks().size(), 1u);
    // Gone, in open view: kept while unseen under `free_after`, then dropped
    // (not coasted 1.5 s) where the floor returns; an empty cloud says nothing
    // of the place, and the track coasts.
    const auto gone = [&](double t0, int scans) {
      for (int k = 0; k < scans; ++k) {
        std::vector<Point> cloud;
        if (floor_seen)
          synthetic::floor(cloud);
        seg.load(cloud, Pose{}, 0.0);
        seg.bin();
        tracker.associate(t0 + k * 0.1, Pose{}, seg.blobs(Pose{}), seg);
        tracker.settle(Pose{}, seg);
      }
    };
    gone(1.0, 5);
    EXPECT_EQ(tracker.tracks().size(), 1u);
    gone(1.5, 2);
    EXPECT_EQ(tracker.tracks().size(), floor_seen ? 0u : 1u) << floor_seen;
  }
}

TEST(Tracker, CoastsATrackHiddenBehindSomethingLongerWhileAPerson) {
  Params params;
  Segmenter seg(params);
  for (const bool person : {false, true}) {
    Tracker tracker(params);
    run(tracker, seg, 10,
        [](int, auto &c) { synthetic::person(c, 4.0f, 0.0f); });
    if (person) {
      tracker.tracks()[0].named_frames = params.name_frames;
      tracker.tracks()[0].last_box = 0.9;
    }
    // A screen between the robot and the person: the place is not seen empty,
    // the track coasts.
    const auto screen = [](int, auto &c) {
      synthetic::furniture(c, 2.0f, 0.0f, 0.1f, 1.5f, 1.8f);
    };
    run(tracker, seg, 16, screen,
        1.0); // 1.6 s: past the 1.5 s coast, inside the named 3 s
    EXPECT_EQ(tracker.tracks().size(), person ? 1u : 0u) << person;
  }
}

TEST(Tracker, MergesTwinsUnlessACameraBoxedThemApart) {
  Params params;
  Segmenter seg(params);
  for (const bool boxed_apart : {false, true}) {
    Tracker tracker(params);
    run(tracker, seg, 10,
        [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); });
    // A second confirmed track on the same place, younger.
    Track twin =
        synthetic::track(99, tracker.tracks()[0].x[0] + 0.1, 0.0, 1.0, 0);
    if (boxed_apart) {
      twin.boxed.add({1, 0.95, 0});
      tracker.tracks()[0].boxed.add({1, 0.95, 1});
    }
    tracker.tracks().push_back(twin);
    run(
        tracker, seg, 4, [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); },
        1.0);
    EXPECT_EQ(tracker.tracks().size(), boxed_apart ? 2u : 1u) << boxed_apart;
    EXPECT_EQ(tracker.tracks()[0].id, 1u);
  }
}

TEST(Tracker, ATwinsCountRestartsWhenTheyPartAndIsKeptPerPartner) {
  Params params;
  Segmenter seg(params);
  Tracker tracker(params);
  run(tracker, seg, 10, [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); });
  tracker.tracks().push_back(
      synthetic::track(99, tracker.tracks()[0].x[0] + 0.1, 0.0, 1.0, 0));
  // Two scans beside, then apart (moved 1 m off), then two scans beside again:
  // never three running.
  run(
      tracker, seg, 2, [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); },
      1.0);
  ASSERT_EQ(tracker.tracks().size(), 2u);
  EXPECT_EQ(tracker.tracks()[1].near_scans, 2u);
  tracker.tracks()[1].x[1] = 1.0;
  tracker.tracks()[1].last_seen = 1.2;
  tracker.associate(1.2, Pose{}, {}, seg);
  tracker.settle(Pose{}, seg);
  EXPECT_EQ(tracker.tracks()[1].near_scans, 0u);
}

// The pipeline's order for one cloud: associate, the frames, settle. A twin two
// scans beside an older track whose first distinct boxes come with the scan
// that would merge it stays.
TEST(Tracker, ATwinBoxedApartByTheFramesOfTheMergingScanStays) {
  Params params;
  Segmenter seg(params);
  Evidence evidence(params);
  for (const bool frames_first : {true, false}) {
    Tracker tracker(params);
    run(tracker, seg, 10,
        [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); });
    tracker.tracks().push_back(
        synthetic::track(99, tracker.tracks()[0].x[0], 0.2, 1.0, 0));
    run(
        tracker, seg, 2, [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); },
        1.0);
    ASSERT_EQ(tracker.tracks()[1].near_scans, 2u);
    // One frame boxing the two apart: two boxes side by side, neither inside
    // the other.
    Frame f;
    f.camera_id = 1;
    f.stamp = 1.2;
    f.bearing_left = 0.8f;
    f.bearing_right = -0.8f;
    const double a0 = std::atan2(tracker.tracks()[0].x[1],
                                 tracker.tracks()[0].x[0]),
                 a1 = std::atan2(0.2, tracker.tracks()[1].x[0]);
    f.boxes[0] = {{400, 100, 480, 900},
                  0.9f,
                  static_cast<float>(a0 + 0.02),
                  static_cast<float>(a0 - 0.02)};
    f.boxes[1] = {{300, 100, 380, 900},
                  0.9f,
                  static_cast<float>(a1 + 0.02),
                  static_cast<float>(a1 - 0.02)};
    f.box_count = 2;
    std::vector<Point> cloud;
    synthetic::floor(cloud);
    synthetic::person(cloud, 3.0f, 0.0f);
    seg.load(cloud, Pose{}, 0.0);
    seg.bin();
    tracker.associate(1.2, Pose{}, seg.blobs(Pose{}), seg);
    if (frames_first)
      evidence.apply(f, tracker.tracks(), 1.2, Pose{});
    tracker.settle(Pose{}, seg);
    if (!frames_first)
      evidence.apply(f, tracker.tracks(), 1.2, Pose{});
    EXPECT_EQ(tracker.tracks().size(), frames_first ? 2u : 1u) << frames_first;
  }
}

TEST(Tracker, ATwinMergedIntoAnOlderTrackLeavesItsSeparationsThere) {
  Params params;
  Segmenter seg(params);
  Tracker tracker(params);
  run(tracker, seg, 10, [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); });
  // A twin boxed apart from a third track (2 m away) merges into the first: the
  // first is then apart from the third too.
  Track twin = synthetic::track(98, tracker.tracks()[0].x[0], 0.1, 1.0, 0);
  Track third = synthetic::track(99, 3.0, 2.0, 1.0, 0);
  twin.boxed.add({1, 0.95, 0});
  third.boxed.add({1, 0.95, 1});
  tracker.tracks().push_back(twin);
  tracker.tracks().push_back(third);
  run(
      tracker, seg, 4,
      [](int, auto &c) {
        synthetic::person(c, 3.0f, 0.0f);
        synthetic::person(c, 3.0f, 2.0f);
      },
      1.0);
  ASSERT_EQ(tracker.tracks().size(), 2u);
  EXPECT_TRUE(tracker.tracks()[0].boxed.apart(tracker.tracks()[1].boxed));
}

TEST(FrameKeys, AMergeKeepsTheNewestEightWhateverTheirOrder) {
  FrameKeys newer, older, third;
  for (int k = 10; k < 18; ++k)
    newer.add({1, k * 0.1, 0});
  for (int k = 1; k < 9; ++k)
    older.add({1, k * 0.1, 0});
  third.add({1, 1.0, 1}); // boxed apart from `newer` in the frame at 1.0 s
  ASSERT_TRUE(newer.apart(third));
  newer.merge(older);
  EXPECT_TRUE(newer.apart(third));
  EXPECT_FALSE(newer.counted({1, 0.1, 0}));
  // Eviction stays oldest first after a merge.
  newer.add({1, 1.8, 0});
  EXPECT_FALSE(newer.apart(third));
  EXPECT_TRUE(newer.counted({1, 1.1, 0}));
}

TEST(Tracker, ATwinIsNeverMergedIntoATrackExpiringOnTheSameScan) {
  Params params;
  Segmenter seg(params);
  Tracker tracker(params);
  // An older unnamed track unseen since 0 s, so its 1.5 s coast ends at 1.5 s;
  // a younger one seen now, 0.1 m off, two scans beside it already. No floor
  // returned: nothing is seen empty.
  Track old = synthetic::track(1, 4.0, 0.0, 0.0, 0);
  old.born = -1.0;
  Track young = synthetic::track(2, 4.0, 0.1, 1.5, 0);
  young.born = 1.0;
  young.near_id = 1;
  young.near_scans = 2;
  tracker.tracks() = {old, young};
  seg.load({}, Pose{}, 0.0);
  seg.bin();
  tracker.associate(1.5, Pose{}, {}, seg);
  tracker.settle(Pose{}, seg);
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.tracks()[0].id, 2u);
  ASSERT_EQ(tracker.dropped().size(), 1u);
  EXPECT_EQ(tracker.dropped()[0].id, 1u);
}

TEST(Tracker, AWalkingNamedPersonKeepsTheirNameOnlyWithWalkOn) {
  for (const double walk_m : {std::numeric_limits<double>::infinity(), 1.0}) {
    Params params;
    params.named_within = 10.0;
    params.walk_m = walk_m;
    Segmenter seg(params);
    Tracker tracker(params);
    // Boxed at the start, then walking 0.5 m/s out of the cameras' view for 15
    // s.
    run(tracker, seg, 5,
        [](int k, auto &c) { synthetic::person(c, 3.0f, -1.0f + 0.05f * k); });
    ASSERT_EQ(tracker.tracks().size(), 1u);
    tracker.tracks()[0].named_frames = 2;
    tracker.tracks()[0].last_box = 0.4;
    run(
        tracker, seg, 150,
        [](int k, auto &c) { synthetic::person(c, 3.0f, -0.75f + 0.05f * k); },
        0.5);
    ASSERT_EQ(tracker.tracks().size(), 1u);
    EXPECT_EQ(tracker.tracks()[0].known(params, 15.4), std::isfinite(walk_m))
        << walk_m;
    // Standing still from there: the name lapses after named_within either way.
    run(
        tracker, seg, 120,
        [](int, auto &c) { synthetic::person(c, 3.0f, 6.75f); }, 15.5);
    ASSERT_EQ(tracker.tracks().size(), 1u);
    EXPECT_FALSE(tracker.tracks()[0].known(params, 27.4)) << walk_m;
  }
}

TEST(Tracker, AStrideIsASteadyWalkNotAHopOrAJitter) {
  Params params;
  params.unseen_m = 1.0;
  const Tracker tracker(params);
  // Matched places at 10 Hz: (t, x, y).
  const auto path = [](const std::function<std::array<double, 2>(int)> &at,
                       int n) {
    std::deque<std::array<double, 3>> p;
    for (int k = 0; k < n; ++k) {
      const auto xy = at(k);
      p.push_back({0.1 * k, xy[0], xy[1]});
    }
    return p;
  };
  // 0.5 m/s for 2.5 s: 1.25 m made, steadily.
  const auto walk = path([](int k) { return std::array{0.05 * k, 0.0}; }, 26);
  EXPECT_TRUE(tracker.strides(walk, 2.5));
  // The same, but only 1.5 s of it: too short to judge.
  const auto short_walk =
      path([](int k) { return std::array{0.1 * k, 0.0}; }, 16);
  EXPECT_FALSE(tracker.strides(short_walk, 1.5));
  // A still column whose track hops 1.2 m to another and stays: a jump.
  const auto hop =
      path([](int k) { return std::array{k < 13 ? 0.0 : 1.2, 0.0}; }, 26);
  EXPECT_FALSE(tracker.strides(hop, 2.5));
  // A zigzag making 1.25 m by walking 3.4: a jittering column.
  const auto zigzag = path(
      [](int k) { return std::array{0.05 * k, k % 2 ? 0.065 : -0.065}; }, 26);
  EXPECT_FALSE(tracker.strides(zigzag, 2.5));
  // Off: never.
  const Tracker off{Params{}};
  EXPECT_FALSE(off.strides(walk, 2.5));
}

TEST(Tracker, AMergeKeepsAStridesStartAndEndTogether) {
  // The survivor never strode; the merged twin strode from 1.0 to 2.5 s: the
  // survivor takes that walk whole.
  Track old, young;
  young.striding_since = 1.0;
  young.last_stride = 2.5;
  take_stride(old, young);
  EXPECT_EQ(old.striding_since, 1.0);
  EXPECT_EQ(old.last_stride, 2.5);
  // The survivor strode long ago (0 to 0.5 s), the twin briefly just now (2.4
  // to 2.5 s): the twin's 0.1 s, never 0 to 2.5 s.
  Track stale, brief;
  stale.striding_since = 0.0;
  stale.last_stride = 0.5;
  brief.striding_since = 2.4;
  brief.last_stride = 2.5;
  take_stride(stale, brief);
  EXPECT_EQ(stale.striding_since, 2.4);
  EXPECT_EQ(stale.last_stride, 2.5);
  // A twin that strode earlier than the survivor changes nothing.
  take_stride(brief, old);
  EXPECT_EQ(brief.striding_since, 2.4);
}

// The tracker names the survivor of a twin merge (seen in a crowd test),
// and none for a track lost to its coast.
TEST(Tracker, AMergedTwinNamesItsSurvivor) {
  Params params;
  Segmenter seg(params);
  Tracker tracker(params);
  run(tracker, seg, 10, [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); });
  Track twin =
      synthetic::track(99, tracker.tracks()[0].x[0] + 0.1, 0.0, 1.0, 0);
  tracker.tracks().push_back(twin);
  bool named = false;
  for (int k = 0; k < 4 && !named; ++k) {
    run(
        tracker, seg, 1, [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); },
        1.0 + 0.1 * k);
    for (const Dropped &d : tracker.dropped())
      if (d.id == 99) {
        ASSERT_TRUE(d.into.has_value());
        EXPECT_EQ(*d.into, 1u);
        named = true;
      }
  }
  EXPECT_TRUE(named);
}

TEST(Tracker, AHiddenTrackKeepsItsIdentityThroughItsFirstBoxBackAndAMerge) {
  Params params;
  Segmenter seg(params);
  // Two cases from review: a track hidden behind a nearer body (its name taken at
  // 0.8 s) gets a first box back at 0.9 s (one frame: not yet named), then the
  // LiDAR loses it behind a screen for 1.6 s: it coasts as a person (3 s), not
  // the 1.5 s of an unnamed track.
  {
    Tracker tracker(params);
    run(tracker, seg, 10,
        [](int, auto &c) { synthetic::person(c, 4.0f, 0.0f); });
    Track &t = tracker.tracks()[0];
    t.hidden_at = 0.8;
    t.named_frames = 1;
    t.last_box = 0.9;
    run(
        tracker, seg, 16,
        [](int, auto &c) {
          synthetic::furniture(c, 2.0f, 0.0f, 0.1f, 1.5f, 1.8f);
        },
        1.0);
    EXPECT_EQ(tracker.tracks().size(), 1u);
  }
  // A hidden twin merged into an older unnamed track: the survivor is hidden.
  {
    Tracker tracker(params);
    run(tracker, seg, 10,
        [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); });
    Track twin =
        synthetic::track(99, tracker.tracks()[0].x[0] + 0.1, 0.0, 1.0, 0);
    twin.hidden_at = 0.95;
    tracker.tracks()[0].named_frames = 0;
    tracker.tracks().push_back(twin);
    run(
        tracker, seg, 4, [](int, auto &c) { synthetic::person(c, 3.0f, 0.0f); },
        1.0);
    ASSERT_EQ(tracker.tracks().size(), 1u);
    EXPECT_EQ(tracker.tracks()[0].hidden_at, 0.95);
    EXPECT_TRUE(tracker.tracks()[0].hidden(params, 1.4));
  }
}
