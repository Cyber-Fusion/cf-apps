#include <gtest/gtest.h>

#include <cmath>

#include "detection/evidence.hpp"
#include "detection/persons.hpp"
#include "detection/segment.hpp"
#include "detection/tracker.hpp"
#include "synthetic.hpp"

using namespace detection;
using synthetic::track;

namespace {
/// One cloud's step over tracks built in the test.
void step(Persons &persons, double t, std::vector<Track> tracks,
          const std::vector<Dropped> &dropped,
          const std::function<bool(const Vec3 &)> &empty) {
  persons.step(t, tracks, dropped, empty);
}
const auto never_empty = [](const Vec3 &) { return false; };
const auto always_empty = [](const Vec3 &) { return true; };
} // namespace

TEST(Persons, OnlyANamedTrackBoxedLatelyEnoughIsAPerson) {
  Params params;
  params.named_within = 10.0;
  Persons persons(params);
  step(persons, 1.0,
       {track(1, 2, 0, 1.0, 1, 1.0), track(2, 4, 0, 1.0, 2, -20.0)}, {},
       never_empty);
  EXPECT_TRUE(persons.persons().empty()); // one frame only; a box 21 s old
  step(persons, 1.1, {track(1, 2, 0, 1.1, 2, 1.0)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, 1u);
  EXPECT_EQ(persons.persons()[0].track, 1u);
}

TEST(Persons, APersonWhoseNameLapsesIsHiddenAndReturnsUnderTheSameId) {
  Params params;
  params.named_within = 3.0;
  Persons persons(params);
  const auto shown = [&] {
    std::vector<std::uint32_t> ids;
    for (const auto &p : persons.persons())
      if (p.shown)
        ids.push_back(p.id);
    return ids;
  };
  step(persons, 1.0, {track(1, 2, 0, 1.0, 2, 1.0)}, {}, never_empty);
  EXPECT_EQ(shown(), std::vector<std::uint32_t>{1});
  // The same track, its last box now 3 s old: hidden, still bound, not held.
  step(persons, 4.0, {track(1, 2, 0, 4.0, 2, 1.0)}, {}, never_empty);
  EXPECT_TRUE(shown().empty());
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].track, 1u);
  // Boxed again: the same person.
  step(persons, 4.1, {track(1, 2, 0, 4.1, 2, 4.05)}, {}, never_empty);
  EXPECT_EQ(shown(), std::vector<std::uint32_t>{1});
  // A name the camera revoked, then gave back: the same person.
  step(persons, 4.2, {track(1, 2, 0, 4.2, 0, 4.05)}, {}, never_empty);
  EXPECT_TRUE(shown().empty());
  step(persons, 4.3, {track(1, 2, 0, 4.3, 2, 4.25)}, {}, never_empty);
  EXPECT_EQ(shown(), std::vector<std::uint32_t>{1});
}

TEST(Persons, AHiddenPersonNeitherTakesATwinNorMerges) {
  Params params;
  params.named_within = 3.0;
  Persons persons(params);
  step(persons, 1.0, {track(1, 2, 0, 1.0, 2, 1.0)}, {}, never_empty);
  // Person 1 hidden (its name lapsed); a named track 0.3 m away is a person of
  // its own, and stays one beside it.
  for (double t = 4.0; t < 5.5; t += 0.1)
    step(persons, t, {track(1, 2, 0, t, 2, 1.0), track(2, 2.3, 0, t, 2, t)}, {},
         never_empty);
  std::vector<std::uint32_t> ids;
  for (const auto &p : persons.persons())
    if (p.shown)
      ids.push_back(p.id);
  EXPECT_EQ(ids, std::vector<std::uint32_t>{2});
  EXPECT_EQ(persons.persons().size(), 2u);
}

TEST(Persons, HoldsAnOrphanAndANewTrackNearbyContinuesIt) {
  Params params;
  Persons persons(params);
  step(persons, 1.0, {track(1, 2, 0, 1.0)}, {}, never_empty);
  // The track is lost: the person is held where it was.
  step(persons, 1.5, {}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_FALSE(persons.persons()[0].track);
  EXPECT_FALSE(persons.persons()[0].velocity_valid);
  // 1.5 s later a new track 2 m away: within 1 m + 1 m/s of the gap, so the
  // same person.
  step(persons, 2.5, {track(7, 4, 0, 2.5)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, 1u);
  EXPECT_EQ(persons.persons()[0].track, 7u);
}

TEST(Persons, AnOrphanPastItsHoldIsNotContinued) {
  Params params;
  Persons persons(params);
  step(persons, 1.0, {track(1, 2, 0, 1.0)}, {}, never_empty);
  step(persons, 2.0, {}, {}, never_empty);
  // 2.6 s unseen: past the hold, though within reach of where it could have
  // walked.
  step(persons, 3.6, {track(7, 3, 0, 3.6)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, 2u);
}

TEST(Persons, ReleasesAnOrphanAfterTheHoldOrWhereTheFloorIsSeenEmpty) {
  Params params;
  Persons persons(params);
  step(persons, 1.0, {track(1, 2, 0, 1.0)}, {}, never_empty);
  step(persons, 3.4, {}, {}, never_empty);
  EXPECT_EQ(persons.persons().size(), 1u);
  step(persons, 3.6, {}, {}, never_empty);
  EXPECT_TRUE(persons.persons().empty());
  step(persons, 4.0, {track(2, 2, 0, 4.0)}, {}, never_empty);
  // Unseen 0.2 s: held even where empty (`release_after`, the measured rule);
  // then released.
  step(persons, 4.2, {}, {}, always_empty);
  EXPECT_EQ(persons.persons().size(), 1u);
  step(persons, 4.4, {}, {}, always_empty);
  EXPECT_TRUE(persons.persons().empty());
}

TEST(Persons, ATwinBesideABoundPersonIsNotASecondPersonUnlessBoxedApart) {
  Params params;
  Persons persons(params);
  step(persons, 1.0, {track(1, 2, 0, 1.0), track(2, 2.4, 0, 1.0)}, {},
       never_empty);
  EXPECT_EQ(persons.persons().size(), 1u);
  Track a = track(1, 2, 0, 1.1), b = track(2, 2.4, 0, 1.1);
  a.boxed.add({1, 1.05, 0});
  b.boxed.add({1, 1.05, 1});
  step(persons, 1.1, {a, b}, {}, never_empty);
  EXPECT_EQ(persons.persons().size(), 2u);
}

TEST(Persons, TwoPersonsTogetherForHalfASecondBecomeOneTheOlderKept) {
  Params params;
  Persons persons(params);
  // Two persons apart, then they walk together (0.3 m) for 0.6 s.
  step(persons, 1.0, {track(1, 2, 0, 1.0), track(2, 2, 2, 1.0)}, {},
       never_empty);
  ASSERT_EQ(persons.persons().size(), 2u);
  for (const double t : {1.1, 1.2, 1.3, 1.4})
    step(persons, t, {track(1, 2, 0, t), track(2, 2, 0.3, t)}, {}, never_empty);
  EXPECT_EQ(persons.persons().size(), 2u); // together 0.4 s
  // They part for a moment: the time together starts again.
  step(persons, 1.5, {track(1, 2, 0, 1.5), track(2, 2, 1.0, 1.5)}, {},
       never_empty);
  for (const double t : {1.6, 1.7, 1.8, 1.9})
    step(persons, t, {track(1, 2, 0, t), track(2, 2, 0.3, t)}, {}, never_empty);
  EXPECT_EQ(persons.persons().size(), 2u);
  for (const double t : {2.0, 2.1})
    step(persons, t, {track(1, 2, 0, t), track(2, 2, 0.3, t)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u); // 0.6 s running
  EXPECT_EQ(persons.persons()[0].id, 1u);
}

TEST(
    Persons,
    ATrackRemovedAfterItsNameLapsedTakesItsPersonAlongButALostOneLeavesItHeld) {
  Params params;
  for (const bool known : {false, true}) {
    Persons persons(params);
    step(persons, 1.0, {track(1, 2, 0, 1.0)}, {}, never_empty);
    step(persons, 1.1, {}, {{1, known, {}, std::nullopt}}, never_empty);
    EXPECT_EQ(persons.persons().size(), known ? 1u : 0u) << known;
  }
}

TEST(Persons, AnOrphanExpiringThisStepTakesNoLivePersonWithIt) {
  Params params;
  Persons persons(params);
  // An older person, held as an orphan from 1.0 s; a younger one walks up
  // beside it at 3.0 s, so its half second beside the orphan is up at 3.5 s,
  // the tick the orphan's 2.5 s hold ends.
  step(persons, 1.0, {track(1, 2, 0, 1.0), track(2, 4, 0, 1.0)}, {},
       never_empty);
  for (int k = 11; k <= 35; ++k) {
    const double t = k / 10.0;
    step(persons, t, {track(2, k < 30 ? 4.0 : 2.3, 0, t)}, {}, never_empty);
    if (k == 34) {
      EXPECT_EQ(persons.persons().size(), 2u);
    }
  }
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, 2u);
}

TEST(Persons, ASurvivorOfAMergeKeepsTheSeparationsOfThePersonMergedIn) {
  Params params;
  Persons persons(params);
  // A in the middle, B and C 0.4 m either side of it; one frame boxed B and C
  // apart, nothing A.
  Track b = track(2, 2, 0.4, 1.0), c = track(3, 2, -0.4, 1.0);
  b.boxed.add({1, 0.9, 0});
  c.boxed.add({1, 0.9, 1});
  // Established apart first (a twin is never created beside a bound person),
  // then together.
  step(persons, 1.0,
       {track(1, 2, 0, 1.0), track(2, 2, 1.5, 1.0), track(3, 2, -1.5, 1.0)}, {},
       never_empty);
  ASSERT_EQ(persons.persons().size(), 3u);
  for (int k = 11; k <= 18; ++k) {
    const double t = k / 10.0;
    b.last_seen = c.last_seen = t;
    step(persons, t, {track(1, 2, 0, t), b, c}, {}, never_empty);
  }
  // One of B and C merged into A; the other, boxed apart from it, stays.
  EXPECT_EQ(persons.persons().size(), 2u);
}

TEST(Persons, AnOrphanIsNeverContinuedByATrackBoxedApartFromIt) {
  Params params;
  Persons persons(params);
  Track a = track(1, 2, 0, 1.0), b = track(2, 2, 3, 1.0, 0); // B not yet named
  a.boxed.add({1, 0.9, 0});
  b.boxed.add({1, 0.9, 1});
  step(persons, 1.0, {a, b}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  // A's track is lost; B, named now, walks to where A stood.
  b = track(2, 2, 0.3, 1.5);
  b.boxed.add({1, 0.9, 1});
  step(persons, 1.5, {b}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 2u);
  EXPECT_EQ(persons.persons()[1].track, 2u);
  EXPECT_EQ(persons.persons()[1].id, 2u);
}

TEST(Persons, ASuppressedTwinsSeparationsPassToThePersonItIsTakenFor) {
  Params params;
  Persons persons(params);
  step(persons, 1.0, {track(1, 2, 0, 1.0)}, {}, never_empty);
  // B and C, boxed apart from each other, newly named 0.4 m either side of A.
  Track b = track(2, 2, 0.4, 1.1), c = track(3, 2, -0.4, 1.1);
  b.boxed.add({1, 1.05, 0});
  c.boxed.add({1, 1.05, 1});
  step(persons, 1.1, {track(1, 2, 0, 1.1), b, c}, {}, never_empty);
  // B is taken for A; A now carries B's separation from C, so C is someone
  // else.
  EXPECT_EQ(persons.persons().size(), 2u);
}

TEST(Persons, APersonsSeparationsReachTheTrackItBinds) {
  Params params;
  Persons persons(params);
  Track a = track(1, 2, 0, 1.0);
  a.boxed.add({1, 0.95, 0});
  step(persons, 1.0, {a}, {}, never_empty);
  step(persons, 1.5, {}, {}, never_empty); // A's track lost: held
  std::vector<Track> tracks = {track(7, 2.2, 0, 2.0)};
  persons.step(2.0, tracks, {}, never_empty);
  ASSERT_EQ(persons.persons()[0].id, 1u);
  FrameKeys other;
  other.add({1, 0.95, 1});
  EXPECT_TRUE(tracks[0].boxed.apart(
      other)); // the tracker will never merge it with that one
}

TEST(Persons, ABoundPersonTakesThisCloudsEvidenceBeforeANewTrackIsJudged) {
  Params params;
  Persons persons(params);
  step(persons, 1.0, {track(1, 2, 0, 1.0)}, {}, never_empty);
  // This cloud's frame boxed the bound person's track and a newcomer 0.4 m off
  // apart; the newcomer comes first in the list.
  Track bound = track(1, 2, 0, 1.1), newcomer = track(2, 2, 0.4, 1.1);
  bound.boxed.add({1, 1.05, 0});
  newcomer.boxed.add({1, 1.05, 1});
  step(persons, 1.1, {newcomer, bound}, {}, never_empty);
  EXPECT_EQ(persons.persons().size(), 2u);
}

TEST(Persons, AnOrphanKeepsTheSeparationsItsTrackGainedOnItsLastCloud) {
  Params params;
  Persons persons(params);
  step(persons, 1.0, {track(1, 2, 0, 1.0)}, {}, never_empty);
  // The track's last frame boxed it apart from another; then it was removed
  // with that cloud.
  Dropped gone{1, true, {}, std::nullopt};
  gone.boxed.add({1, 1.05, 0});
  step(persons, 1.1, {}, {gone}, never_empty);
  Track other = track(2, 2.2, 0, 1.2);
  other.boxed.add({1, 1.05, 1});
  step(persons, 1.2, {other}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 2u);
  EXPECT_FALSE(persons.persons()[0].track); // the orphan, not continued
}

TEST(Persons, SeparationsAPersonTookReachItsTrackBeforeTheTrackersNextMerge) {
  Params params;
  Persons persons(params);
  step(persons, 1.0, {track(1, 2, 0, 1.0)}, {}, never_empty);
  // B, boxed apart from C, is taken for A; C is 0.2 m from A, unnamed (no
  // person), two scans beside A's track already.
  Track b = track(2, 2, 0.4, 1.1), c = track(3, 2, -0.2, 1.1, 0);
  b.boxed.add({1, 1.05, 0});
  c.boxed.add({1, 1.05, 1});
  c.near_id = 1;
  c.near_scans = 2;
  std::vector<Track> tracks = {track(1, 2, 0, 1.1), b, c};
  tracks[0].born = 0.0;
  persons.step(1.1, tracks, {}, never_empty);
  EXPECT_TRUE(tracks[0].boxed.apart(tracks[2].boxed));
  // The tracker's next settle: C beside A a third scan, but boxed apart from
  // what A was taken for.
  Segmenter seg(params);
  seg.load({}, Pose{}, 0.0);
  seg.bin();
  Tracker tracker(params);
  tracker.tracks() = {tracks[0], tracks[2]};
  tracker.associate(1.2, Pose{}, {}, seg);
  tracker.settle(Pose{}, seg);
  EXPECT_EQ(tracker.tracks().size(), 2u);
}

TEST(Persons, AWalkingColumnNoCameraNamesIsAnUnseenPersonOnlyWhenAskedFor) {
  // Track 1 walks (its last stride now), no camera names it.
  const auto walking = [](double t) {
    Track tr = track(1, 2, 0, t, 0, -1e9);
    tr.last_stride = t;
    tr.striding_since = 0.0;
    return tr;
  };
  {
    Params params; // unseen_m off: nobody
    Persons persons(params);
    step(persons, 1.0, {walking(1.0)}, {}, never_empty);
    EXPECT_TRUE(persons.persons().empty());
  }
  {
    // A stride not yet held `unseen_for`: nobody yet.
    Params params;
    params.unseen_m = 1.0;
    Persons persons(params);
    Track young = walking(1.0);
    young.striding_since = 0.5;
    step(persons, 1.0, {young}, {}, never_empty);
    EXPECT_TRUE(persons.persons().empty());
  }
  Params params;
  params.named_within = 10.0;
  params.unseen_m = 1.0;
  Persons persons(params);
  step(persons, 1.0, {walking(1.0)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_TRUE(persons.persons()[0].shown);
  EXPECT_TRUE(persons.persons()[0].unseen);
  const std::uint32_t id = persons.persons()[0].id;
  // Stopped: shown for `unseen_hold`, then hidden, still bound.
  Track still = track(1, 2, 0, 2.5, 0, -1e9);
  still.last_stride = 1.0;
  still.striding_since = 0.0;
  step(persons, 2.5, {still}, {}, never_empty);
  EXPECT_TRUE(persons.persons()[0].shown);
  still = track(1, 2, 0, 3.5, 0, -1e9);
  still.last_stride = 1.0;
  still.striding_since = 0.0;
  step(persons, 3.5, {still}, {}, never_empty);
  EXPECT_FALSE(persons.persons()[0].shown);
  // A camera names it: the same person, named.
  step(persons, 3.6, {track(1, 2, 0, 3.6, 2, 3.6)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, id);
  EXPECT_TRUE(persons.persons()[0].shown);
  EXPECT_FALSE(persons.persons()[0].unseen);
}

TEST(Persons, ACameraNamingTheColumnBesideAnUnseenPersonNamesThatPerson) {
  Params params;
  params.named_within = 10.0;
  params.unseen_m = 1.0;
  Persons persons(params);
  Track unseen = track(1, 2, 0, 1.0, 0, -1e9);
  unseen.last_stride = 1.0;
  unseen.striding_since = 0.0;
  step(persons, 1.0, {unseen}, {}, never_empty);
  const std::uint32_t id = persons.persons()[0].id;
  // A named track 0.1 m away (the same person split): the person follows it,
  // under its id, named; the unseen track is its twin.
  unseen.last_stride = 1.1;
  unseen.striding_since = 0.0;
  step(persons, 1.1, {unseen, track(2, 2.1, 0, 1.1, 2, 1.1)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, id);
  EXPECT_EQ(persons.persons()[0].track, 2u);
  EXPECT_FALSE(persons.persons()[0].unseen);
}

TEST(Persons, ANamedPersonOutlivesAnUnseenOneBesideItWhateverTheirAges) {
  Params params;
  params.named_within = 10.0;
  params.unseen_m = 1.0;
  Persons persons(params);
  // An unseen person first; a named one born later 1.5 m away, both bound,
  // then 0.4 m apart (within the merge's reach) for over `merge_after`.
  for (int k = 0; k <= 12; ++k) {
    const double t = 1.0 + 0.1 * k;
    Track unseen = track(1, 2, 0, t, 0, -1e9);
    unseen.last_stride = t;
    unseen.striding_since = 0.0;
    std::vector<Track> tracks = {unseen};
    if (k >= 1)
      tracks.push_back(track(2, k < 4 ? 3.5 : 2.4, 0, t, 2, t));
    step(persons, t, tracks, {}, never_empty);
  }
  std::vector<std::uint32_t> shown;
  for (const auto &p : persons.persons())
    if (p.shown)
      shown.push_back(p.track.value_or(0));
  EXPECT_EQ(shown, std::vector<std::uint32_t>{2});
}

// One body on two tracks, merged by the tracker (in a crowd test: one
// person at the robot under two ids; in a walk: a ghost
// track on a person): the merged track's person goes on with the survivor's at
// once, never held 2.5 s as an orphan beside it.
TEST(Persons, ATrackMergedIntoASurvivorTakesNoOrphanAlong_Crowd86_6_V2b65_8) {
  Params params;
  Persons persons(params);
  // Two persons established apart, then on one body.
  step(persons, 1.0, {track(1, 2, 0, 1.0), track(2, 2, 2, 1.0)}, {},
       never_empty);
  ASSERT_EQ(persons.persons().size(), 2u);
  step(persons, 1.1, {track(1, 2, 0, 1.1), track(2, 2, 0.3, 1.1)}, {},
       never_empty);
  ASSERT_EQ(persons.persons().size(), 2u);
  // The tracker merges 2 into 1: one person at once, the survivor's.
  Dropped merged{2, true, {}, 1u};
  step(persons, 1.2, {track(1, 2, 0, 1.2)}, {merged}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, 1u);
  // A lost track (no survivor) still leaves its person held.
  Persons held(params);
  step(held, 1.0, {track(1, 2, 0, 1.0), track(2, 2, 2, 1.0)}, {}, never_empty);
  Dropped lost{2, true, {}, std::nullopt};
  step(held, 1.1, {track(1, 2, 0, 1.1)}, {lost}, never_empty);
  EXPECT_EQ(held.persons().size(), 2u);
}

// A merged track whose survivor carries no person yet: the person moves onto
// the survivor's track under its own id.
TEST(Persons, APersonOfAMergedTrackMovesOntoASurvivorWithoutOne) {
  Params params;
  params.named_within = 10.0;
  Persons persons(params);
  step(persons, 1.0, {track(2, 2, 0.3, 1.0)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  const std::uint32_t id = persons.persons()[0].id;
  // Track 1 (no person bound to it yet) survives the merge of 2.
  Track survivor = track(1, 2, 0, 1.1);
  Dropped merged{2, true, {}, 1u};
  step(persons, 1.1, {survivor}, {merged}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, id);
  ASSERT_TRUE(persons.persons()[0].track.has_value());
  EXPECT_EQ(*persons.persons()[0].track, 1u);
}

// The same when the merged track's name had lapsed (not known when merged): the
// person still moves onto the survivor, never removed and born again.
TEST(Persons, APersonOfAMergedTrackWhoseNameLapsedMovesOntoTheSurvivorToo) {
  Params params;
  params.named_within = 10.0;
  Persons persons(params);
  step(persons, 1.0, {track(2, 2, 0.3, 1.0)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  const std::uint32_t id = persons.persons()[0].id;
  Dropped merged{2, false, {}, 1u};
  step(persons, 1.1, {track(1, 2, 0, 1.1)}, {merged}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, id);
}

TEST(Persons, APersonHiddenBehindAnotherKeepsTheirIdThroughALostTrack) {
  // A case from review: a person 4.4 m out, named; a nearer person's box (feet 1.3 m)
  // spans them for four frames, so their name goes (no box that could be them);
  // a screen then hides them from the LiDAR for 1.6 s (past an unnamed track's
  // 1.5 s coast: the hidden track coasts on) or 3.2 s (past a person's 3 s:
  // dropped, their person held hidden as an orphan); they come back and are
  // boxed: the same person, not a new id, and never shown while hidden.
  for (const int gap : {16, 32}) {
    Params params;
    Segmenter seg(params);
    Tracker tracker(params);
    Evidence evidence(params);
    Persons persons(params);
    double t = 0.0;
    // A frame of camera 1 at Base's origin (the floor 0.47 m below) looking +x,
    // with a box over bearing 0 whose feet are `feet` m out (none: no box).
    const auto frame = [&](double stamp, double feet) {
      Frame f;
      f.camera_id = 1;
      f.stamp = stamp;
      f.image_w = 768;
      f.image_h = 1024;
      f.origin_z = 0.0;
      f.bearing_left = static_cast<float>(M_PI / 4);
      f.bearing_right = static_cast<float>(-M_PI / 4);
      if (feet > 0.0) {
        Box &b = f.boxes[f.box_count++];
        b.box = {300.0f, 200.0f, 460.0f, 900.0f};
        b.score = 0.9f;
        b.bearing_left = 0.1f;
        b.bearing_right = -0.1f;
        b.foot_depression =
            static_cast<float>(std::atan2(synthetic::kBaseHeight, feet));
      }
      return f;
    };
    const auto scan = [&](auto scene, double feet) {
      std::vector<Point> cloud;
      synthetic::floor(cloud);
      scene(cloud);
      seg.load(cloud, Pose{}, 0.0);
      seg.bin();
      tracker.associate(t, Pose{}, seg.blobs(Pose{}), seg);
      if (feet >= 0.0)
        evidence.apply(frame(t, feet), tracker.tracks(), t, Pose{});
      tracker.settle(Pose{}, seg);
      persons.step(t, tracker.tracks(), tracker.dropped(), [&](const Vec3 &at) {
        return tracker.seen_empty(seg, Pose{}, at);
      });
      t += 0.1;
    };
    const auto shown = [&] {
      std::vector<std::uint32_t> ids;
      for (const auto &p : persons.persons())
        if (p.shown)
          ids.push_back(p.id);
      return ids;
    };
    const auto there = [](auto &c) { synthetic::person(c, 4.4f, 0.0f); };
    for (int k = 0; k < 10; ++k)
      scan(there, k >= 7 ? 4.4 : -1.0); // boxed by its own box from 0.7 s
    ASSERT_EQ(shown().size(), 1u);
    const auto id = shown()[0];
    for (int k = 0; k < 4; ++k)
      scan(there, 1.3); // only the nearer person's box over them
    EXPECT_TRUE(shown().empty());
    for (int k = 0; k < gap; ++k) {
      scan(
          [](auto &c) {
            synthetic::furniture(c, 2.0f, 0.0f, 0.1f, 1.5f, 1.8f);
          },
          -1.0);
      EXPECT_TRUE(shown().empty()) << gap << " " << k;
    }
    EXPECT_EQ(tracker.tracks().empty(), gap > 30) << gap;
    for (int k = 0; k < 6; ++k)
      scan([](auto &c) { synthetic::person(c, 4.4f, 0.1f); }, 4.4);
    ASSERT_EQ(shown().size(), 1u) << gap;
    EXPECT_EQ(shown()[0], id) << gap;
  }
}

TEST(Persons, APersonHiddenOnTheScanTheirTrackIsDroppedIsHeldHidden) {
  // A case from review: the frame that takes a hidden person's name lands on the
  // scan their track's coast ends: dropped as a person (held) but not shown; a
  // named track within reach continues them, shown again under the same id.
  Params params;
  Persons persons(params);
  step(persons, 1.0, {track(1, 4.4, 0.0, 1.0, 2, 0.9)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  const auto id = persons.persons()[0].id;
  EXPECT_TRUE(persons.persons()[0].shown);
  Dropped hidden{1, true, {}, std::nullopt};
  hidden.shown = false;
  step(persons, 1.1, {}, {hidden}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_FALSE(persons.persons()[0].shown);
  EXPECT_FALSE(persons.persons()[0].track);
  step(persons, 1.6, {track(2, 4.5, 0.1, 1.6, 2, 1.5)}, {}, never_empty);
  ASSERT_EQ(persons.persons().size(), 1u);
  EXPECT_EQ(persons.persons()[0].id, id);
  EXPECT_TRUE(persons.persons()[0].shown);
}
