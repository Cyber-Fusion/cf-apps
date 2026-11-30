// The camera's word on the tracks: a processed frame's boxes matched one to one
// with the confirmed tracks inside their bearings (nearest first), so two
// overlapping boxes never name one track; a box never names a track farther
// than its feet allow (the box's bottom ray against the floor under the track:
// the column behind an untracked person is not that person); a track is named
// after `name_frames` frames, and loses its name after `unboxed_frames` frames
// running that look at it, near enough, with no box over it. Judged at the
// frame's own stamp: the robot's pose then, each track predicted to it.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "detection/assignment.hpp"
#include "detection/geometry.hpp"
#include "detection/params.hpp"
#include "detection/tracker.hpp"

namespace detection {

/// One person box of a frame (ayg_msgs/PersonBox).
struct Box {
  std::array<float, 4> box{};
  float score = 0.0f;
  /// Its left and right edges as bearings from the camera's centre, rad,
  /// counterclockwise in Base.
  float bearing_left = 0.0f, bearing_right = 0.0f;
  /// Its bottom's depression from the camera's centre, rad below level in Base
  /// (the ray through the bottom edge's middle); NaN when unknown. The person's
  /// feet are at or below it (a box cut by the image or an occluder ends
  /// higher), so a track it may name is at most `foot_slack` less depressed.
  float foot_depression = std::numeric_limits<float>::quiet_NaN();
  /// Its top's elevation from the camera's centre, rad above level in Base (the
  /// ray through the top edge's middle); NaN when unknown. A box cut by the
  /// image's top is a body rising above that ray, so near: it names only a
  /// track a person no taller than `max_top` would still overtop the ray at.
  float top_elevation = std::numeric_limits<float>::quiet_NaN();
};

/// One processed camera frame (ayg_msgs/PersonBoxes): what it looked at and
/// what it boxed.
struct Frame {
  static constexpr std::size_t kMaxBoxes = 32;
  std::uint32_t camera_id = 0;
  /// The capture stamp, s.
  double stamp = 0.0;
  std::uint32_t image_w = 0, image_h = 0;
  /// The camera's optical centre in Base, m: every bearing is measured from it
  /// (its height, for the boxes' feet; NaN when unknown).
  double origin_x = 0.0, origin_y = 0.0;
  double origin_z = std::numeric_limits<double>::quiet_NaN();
  /// The bearings this frame could see a person at; NaN when unknown (a frame
  /// rebuilt from a record of its boxes): positive evidence only.
  float bearing_left = 0.0f, bearing_right = 0.0f;
  std::array<Box, kMaxBoxes> boxes{};
  std::size_t box_count = 0;
};

/// Applies frames to tracks.
class Evidence {
public:
  explicit Evidence(const Params &params) : params_(params) {}
  /// One frame against `tracks` as they stand at `tracks_t`; `base` is Base in
  /// the people frame at the frame's stamp.
  void apply(const Frame &frame, std::vector<Track> &tracks, double tracks_t,
             const Pose &base);

private:
  Params params_;
  Assignment assignment_;
  struct Seen {
    /// Bearing and range from the camera's centre; the depression of the floor
    /// under the track from it (NaN without the camera's height); the track's
    /// floor point in the people frame.
    double bearing, range, depression;
    Vec3 at;
  };
  std::vector<Seen> seen_; // per track, at the frame's stamp
  std::array<std::uint32_t, Frame::kMaxBoxes>
      group_{}; // per box: its person among the boxes
  std::array<bool, Frame::kMaxBoxes>
      part_{}; // per box: a part of another box's body (`part_top`)
  std::vector<double> floors_; // the tracks' floor heights, for their median
};

} // namespace detection
