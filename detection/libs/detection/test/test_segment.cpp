#include <gtest/gtest.h>

#include "detection/segment.hpp"
#include "synthetic.hpp"

using namespace detection;

TEST(Segment, FitsATiltedFloorAndFindsAPersonButNotADesk) {
  Params params;
  Segmenter seg(params);
  std::vector<Point> cloud;
  synthetic::floor(cloud, 0.02f);
  synthetic::person(cloud, 3.0f, 1.0f, 1.7f,
                    0.02f * 3.0f); // standing on the tilted floor
  synthetic::furniture(cloud, 2.0f, -2.0f, 1.2f, 0.6f,
                       0.75f); // a desk: below the torso band
  seg.load(cloud, Pose{}, 0.0);
  seg.bin();
  EXPECT_NEAR(seg.floor().a, 0.02, 1e-3);
  EXPECT_NEAR(seg.floor().c, -synthetic::kBaseHeight, 1e-3);
  const auto &blobs = seg.blobs(Pose{{10.0, 0.0, 0.0}, {}});
  ASSERT_EQ(blobs.size(), 1u);
  EXPECT_NEAR(blobs[0].bx, 3.0, 0.1);
  EXPECT_NEAR(blobs[0].by, 1.0, 0.1);
  EXPECT_NEAR(blobs[0].at.x, 13.0, 0.1); // placed by Base's pose
  EXPECT_NEAR(blobs[0].hmax, 1.7, 0.05);
  EXPECT_LT(blobs[0].major, 0.7);
}

TEST(Segment, KeepsTheRobotsOwnBodyOut) {
  Params params;
  Segmenter seg(params);
  std::vector<Point> cloud;
  synthetic::floor(cloud);
  synthetic::person(cloud, 0.3f, 0.0f,
                    1.0f); // inside the body box: the stand, the cage
  seg.load(cloud, Pose{}, 0.0);
  seg.bin();
  EXPECT_TRUE(seg.blobs(Pose{}).empty());
}

TEST(Segment, DeskewsEachReturnByTheMotionOverTheScan) {
  Params params;
  Segmenter seg(params);
  // The robot turns 0.1 rad over the 0.1 s scan; a return taken at its end, 3 m
  // ahead in Base then, lies 0.1 rad to the left in Base at the stamp.
  const std::vector<Point> cloud = {{3.0f, 0.0f, 0.0f, 0.1f},
                                    {3.0f, 0.0f, 0.0f, 0.0f}};
  seg.load(cloud, Pose{{0.0, 0.0, 0.0}, Quat::about_z(0.1)}, 0.1);
  seg.bin();
  // Both land in columns: the deskewed one 0.3 m to the left.
  EXPECT_NE(seg.at(Segmenter::cell_of(3.0 * std::cos(0.1)),
                   Segmenter::cell_of(3.0 * std::sin(0.1))),
            nullptr);
  EXPECT_NE(seg.at(Segmenter::cell_of(3.0), 0), nullptr);
}

TEST(Segment, APersonBesideATallShelfIsTheirOwnObject) {
  Params params;
  Segmenter seg(params);
  std::vector<Point> cloud;
  synthetic::floor(cloud);
  // The person's edge at y = 1.2, the shelf's from y = 1.45: one empty cell
  // between, joined at kLink into one object too large to be a person, then
  // split.
  synthetic::person(cloud, 3.0f, 1.0f);
  synthetic::furniture(cloud, 3.0f, 1.65f, 1.2f, 0.4f, 1.8f);
  seg.load(cloud, Pose{}, 0.0);
  seg.bin();
  const auto &blobs = seg.blobs(Pose{});
  ASSERT_EQ(blobs.size(), 2u);
  const auto &person = blobs[0].by < blobs[1].by ? blobs[0] : blobs[1];
  EXPECT_NEAR(person.by, 1.0, 0.1);
  EXPECT_LT(person.major, 0.7);
}
