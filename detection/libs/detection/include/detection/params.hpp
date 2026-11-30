// The people pipeline's parameters, one struct for every stage, with the values
// measured on recorded walks of an office.
#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

#include "detection/geometry.hpp"

namespace detection {

/// Every tunable of the pipeline. The defaults are the measured ones;
/// `named_within` is set by the node (the app's detection.yaml).
struct Params {
  // The cloud.
  /// lidar_link in Base: the static mount from the robot model; nothing until
  /// it is known, and no cloud is placed before (NO_CLOUD).
  std::optional<Pose> mount;
  /// The robot's own body (and its stand) in Base, half extents, m: its returns
  /// are not the room.
  double body_half_x = 0.6, body_half_y = 0.38;
  /// The floor when too few returns are low and near, z in Base, m.
  double floor_z_default = -0.47;
  /// A cloud with fewer valid returns is no cloud (NO_CLOUD).
  std::size_t min_cloud_points = 1000;

  // The objects.
  /// A person's footprint at most, m, and the height their top reaches at least
  /// and at most.
  double max_major = 1.0, max_minor = 0.7, min_top = 0.55, max_top = 2.2;
  /// A person's lowest return at most this high, m (their legs reach the
  /// floor).
  double max_bottom = 0.6;

  // The tracker.
  /// A track is confirmed after `confirm_hits` matches among its last
  /// `confirm_window` scans.
  std::uint32_t confirm_hits = 3, confirm_window = 5;
  /// How long a confirmed track coasts unseen, s, and a named one.
  double coast = 1.5, coast_named = 3.0;
  /// Process noise, m/s^2; measurement noise, m; the Euclidean gate, m.
  double accel = 2.0, meas = 0.08, gate_m = 1.0;
  /// Track-guided support: the columns within this radius of a coasting
  /// confirmed track, for this long after its last match, s.
  double support_r = 0.3, support_for = 1.0;
  /// Two confirmed tracks closer than this for three scans are one (unless
  /// boxed apart), m.
  double twin_m = 0.35;
  /// An unseen track whose place the LiDAR sees empty goes after this long, s.
  double free_after = 0.5;

  // The camera evidence.
  /// A box's bearings are widened by this to match a track, rad (1 degree).
  double box_slack = 0.017453292519943295;
  /// A track inside a frame's bearings is covered by a box this close to it,
  /// rad (2 degrees).
  double cover_slack = 0.03490658503988659;
  /// Frames boxing a track before it is named.
  std::uint32_t name_frames = 2;
  /// Frames running that look at a named track (from 0.9 m to `box_range`, as
  /// far as a box names) with no box that could be it (one over its bearing
  /// whose feet allow it: a person's box in front of a column is not the
  /// column) before it loses its name. A name held to 5 m only kept a chair, a
  /// stack of boxes, a column behind the people a box once named for
  /// `named_within` (seen on recorded walks among people).
  std::uint32_t unboxed_frames = 4;
  double unboxed_near = 0.9, unboxed_far = 8.0;
  /// A box names nothing farther than this, m.
  double box_range = 8.0;
  /// A box names no track whose floor lies more than this above its bottom's
  /// ray, rad (2.5 degrees: the calibration's aim, the box's edge, the floor's
  /// fit): the column behind a person is not that person.
  double foot_slack = 0.04363323129985824;
  /// A box within this of the image's top is cut by it, px (the frame's
  /// pixels).
  double cut_px = 2.0;
  /// A box is a body no wider than this, m (arms and a second body included):
  /// it names no track farther than that width fills the box's bearings at (a
  /// person beside the robot filling a camera: 1.8 m at most on these).
  double span_body = 2.0;
  /// Two boxes of one frame are of one person when one lies
  /// this much inside the other and their tracks' ranges differ by less than
  /// `same_range` m; otherwise they box their tracks apart, and no merge ever
  /// joins those two.
  double same_box = 0.6, same_range = 0.3;
  /// A box mostly inside another (`same_box`) whose top lies within `part_top`
  /// of the other's height from its top, and itself at most `part_height` of
  /// it, is a part of that body the detector boxed again (a head, the upper
  /// body of a person seated behind a desk): it names no track of its own. Its
  /// feet are higher than the body's, so it would name a column farther on its
  /// bearing (one person named at 4.7 and 7.9 m in a test). Only when it is no
  /// whole person: its bottom no foot on the floor (at or above the camera's
  /// level), or a body standing there would reach above `max_top` (a person
  /// farther behind, a child's box round them, is a whole person). Boxes the
  /// image cuts at their top are no evidence of a shared head (`same_box`
  /// then).
  double part_top = 0.1, part_height = 0.7;
  /// A named track that travels `walk_m` within `walk_window` walks, m and s:
  /// it keeps its name for `named_within` after, box or not (a person followed
  /// out of the cameras' view). Off (infinity) until a recording with truth
  /// shows furniture tracks do not walk by it: on rec 2 a 600 s track at a spot
  /// no camera saw kept its name so.
  double walk_m = std::numeric_limits<double>::infinity(), walk_window = 3.0;
  /// A confirmed track no camera names (never, or no longer within
  /// `named_within`) that travels `unseen_m` within `walk_window` is published
  /// as an unseen person (ayg_msgs/Person KIND_UNSEEN: the LiDAR's gait alone)
  /// while it walks and for `unseen_hold` s after, m and s; infinity: off (the
  /// default). A camera naming it makes it a named person under the same id.
  double unseen_m = std::numeric_limits<double>::infinity(), unseen_hold = 2.0;
  /// A stride is steady: over at least `unseen_span` s of the window, no step
  /// between matches longer than `unseen_step` m plus `unseen_speed` m/s for
  /// the time between them, the way walked at most `unseen_winding` times the
  /// distance made (s, m, m/s, ratio).
  double unseen_span = 2.0, unseen_step = 0.1, unseen_speed = 2.5,
         unseen_winding = 2.0;
  /// A stride shows only once it has held on every match this long, s. Chosen
  /// against an empty office (one run of 8 min):
  /// 93 unseen figure-s with no steadiness, 63 with the speed and winding
  /// limits, 15 with this (7 at 2 s, which keeps a fifth of what this shows of
  /// people a camera named sometime).
  double unseen_for = 1.0;
  /// A person whose last box (or walk) is older than this is not published, s
  /// (the session's gate sets it).
  double named_within = std::numeric_limits<double>::infinity();

  // The persons.
  /// An orphan person (its track gone) is held this long at its last place, s;
  /// released sooner where the cloud sees its place empty, once unseen
  /// `release_after` s (the measured rule).
  double hold = 2.5, release_after = 0.3;
  /// A new named track continues an orphan within reach + speed * its gap, m
  /// and m/s.
  double reach = 1.0, reach_speed = 1.0;
  /// A named track this close to a bound person is not a second person, m.
  double twin_person_m = 0.6;
  /// Two persons this close for `merge_after` s are one, m.
  double merge_m = 0.45, merge_after = 0.5;

  // The pose.
  /// GLIM's latest pose carried by the estimator's motion for at most this
  /// long, s.
  double slam_carry = 1.0;
  /// A pose sample this far beyond the newest is not extrapolated, s.
  double pose_extrapolate = 0.1;
};

} // namespace detection
