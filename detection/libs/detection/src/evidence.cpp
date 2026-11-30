#include "detection/evidence.hpp"

#include <algorithm>
#include <cmath>

namespace detection {

namespace {

/// Whether `a` lies between `right` and `left` (counterclockwise), widened by
/// `slack`.
bool between(double a, double left, double right, double slack) {
  return angle_diff(a, right) >= -slack && angle_diff(left, a) >= -slack;
}

/// How much of box `a` lies inside box `b`, 0 to 1.
double inside(const std::array<float, 4> &a, const std::array<float, 4> &b) {
  const double ix = std::max(0.0f, std::min(a[2], b[2]) - std::max(a[0], b[0]));
  const double iy = std::max(0.0f, std::min(a[3], b[3]) - std::max(a[1], b[1]));
  return ix * iy /
         std::max(1.0, static_cast<double>(a[2] - a[0]) * (a[3] - a[1]));
}

} // namespace

void Evidence::apply(const Frame &frame, std::vector<Track> &tracks,
                     double tracks_t, const Pose &base) {
  const Pose to_base = base.inverse();
  const double dt = frame.stamp - tracks_t;
  seen_.resize(tracks.size());
  for (std::size_t k = 0; k < tracks.size(); ++k) {
    const Track &t = tracks[k];
    const Vec3 at = {t.x[0] + dt * t.x[2], t.x[1] + dt * t.x[3], t.z};
    const Vec3 b = to_base.apply(at);
    const double dx = b.x - frame.origin_x, dy = b.y - frame.origin_y;
    const double range = std::hypot(dx, dy);
    // The track's z is the floor under it.
    seen_[k] = {std::atan2(dy, dx), range,
                std::atan2(frame.origin_z - b.z, range), at};
  }

  // Positive: each box names at most one track and each track takes at most one
  // box, the nearest inside the box's bearings first; a box that is a part of
  // another's body (`part_top`) names none.
  const std::size_t n = std::min(frame.box_count, Frame::kMaxBoxes);
  // The camera's height over the floor, judged level (Base may be tilted): its
  // centre in the people frame over the tracks' floor (one floor: their
  // median); unknown without a track or the camera's height.
  double eye_over_floor = std::numeric_limits<double>::quiet_NaN();
  if (std::isfinite(frame.origin_z) && !tracks.empty()) {
    floors_.clear();
    for (const Track &t : tracks)
      floors_.push_back(t.z);
    std::nth_element(floors_.begin(), floors_.begin() + floors_.size() / 2,
                     floors_.end());
    eye_over_floor =
        base.apply({frame.origin_x, frame.origin_y, frame.origin_z}).z -
        floors_[floors_.size() / 2];
  }
  for (std::size_t i = 0; i < n; ++i) {
    const Box &box = frame.boxes[i];
    const auto &a = box.box;
    // A whole person standing on its bottom: no part of another. Its bottom's
    // and top's rays levelled, the floor point under its bottom (none at or
    // above level), and the height a body standing there reaches its top at.
    // Unknown: a whole person.
    bool whole = true;
    if (std::isfinite(box.foot_depression) &&
        std::isfinite(box.top_elevation) && std::isfinite(eye_over_floor)) {
      const double az = box.bearing_right +
                        angle_diff(box.bearing_left, box.bearing_right) / 2.0;
      const auto level = [&](double up) {
        const Vec3 r =
            base.q.rotate({std::cos(up) * std::cos(az),
                           std::cos(up) * std::sin(az), std::sin(up)});
        return std::atan2(r.z, std::hypot(r.x, r.y));
      };
      const double d = -level(-box.foot_depression),
                   e = level(box.top_elevation);
      whole = d > 0.0 && eye_over_floor * (1.0 + std::tan(e) / std::tan(d)) <=
                             params_.max_top;
    }
    part_[i] = false;
    for (std::size_t j = 0;
         j < n && !part_[i] && !whole && a[1] > params_.cut_px; ++j) {
      const auto &b = frame.boxes[j].box;
      const double h = b[3] - b[1];
      part_[i] = j != i && h > 0.0 && b[1] > params_.cut_px &&
                 inside(a, b) > params_.same_box &&
                 a[3] - a[1] <= params_.part_height * h &&
                 std::abs(a[1] - b[1]) <= params_.part_top * h;
    }
  }
  auto &cost = assignment_.costs(n, tracks.size());
  for (std::size_t i = 0; i < n; ++i) {
    if (part_[i])
      continue;
    const Box &box = frame.boxes[i];
    // A box is a body no wider than `span_body` (one the image cuts at its
    // sides is wider still): this near at most.
    const double width = angle_diff(box.bearing_left, box.bearing_right);
    const double span_reach =
        width > 0.0 && width < M_PI
            ? params_.span_body / 2.0 / std::tan(width / 2.0)
            : std::numeric_limits<double>::infinity();
    const bool topped = box.box[1] <= params_.cut_px &&
                        std::isfinite(box.top_elevation) &&
                        std::isfinite(frame.origin_z);
    // A box cut by the top is judged level, in the people frame (Base may be
    // tilted): the top edge's ray there, from the camera's centre there.
    double top_slope = 0.0;
    Vec3 eye{};
    if (topped) {
      const double a = box.bearing_right +
                       angle_diff(box.bearing_left, box.bearing_right) / 2.0;
      const double e = box.top_elevation;
      const Vec3 ray = base.q.rotate(
          {std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)});
      top_slope = ray.z / std::hypot(ray.x, ray.y);
      eye = base.apply({frame.origin_x, frame.origin_y, frame.origin_z});
    }
    for (std::size_t k = 0; k < tracks.size(); ++k) {
      if (!tracks[k].confirmed || seen_[k].range >= params_.box_range ||
          !between(seen_[k].bearing, box.bearing_left, box.bearing_right,
                   params_.box_slack) ||
          // NaN on either side (an unknown foot or height) passes.
          box.foot_depression - seen_[k].depression > params_.foot_slack)
        continue;
      // A wide box is a near body: it names nothing beyond `span_reach`. One
      // cut by the top names nothing a person's top at most `max_top` over the
      // track's floor would not rise above its ray at, the head as much as half
      // a body (`max_major` / 2) nearer than the track's floor point.
      if (seen_[k].range > span_reach)
        continue;
      if (topped) {
        const Vec3 &at = seen_[k].at;
        const double near =
            std::max(0.0, std::hypot(at.x - eye.x, at.y - eye.y) -
                              params_.max_major / 2.0);
        if (at.z + params_.max_top < eye.z + near * top_slope)
          continue;
      }
      cost[i * tracks.size() + k] = seen_[k].range;
    }
  }
  const auto &match = assignment_.solve();
  // Two matched boxes are one person's when one lies mostly
  // inside the other at about one range; such boxes share a group, and only
  // boxes of different groups box apart.
  //
  // A box joins the first earlier group it is the same person as with every
  // member, so the range rule never chains past `same_range` (a group's boxes
  // are pairwise one person).
  const auto same = [&](std::size_t i, std::size_t j) {
    const auto &a = frame.boxes[i].box, &b = frame.boxes[j].box;
    return std::max(inside(a, b), inside(b, a)) > params_.same_box &&
           std::abs(seen_[match[i]].range - seen_[match[j]].range) <
               params_.same_range;
  };
  for (std::size_t i = 0; i < n; ++i) {
    group_[i] = static_cast<std::uint32_t>(i);
    if (match[i] < 0)
      continue;
    for (std::size_t g = 0; g < i; ++g) {
      if (match[g] < 0 || group_[g] != g)
        continue;
      bool all = true;
      for (std::size_t m = g; m < i && all; ++m)
        all = match[m] < 0 || group_[m] != g || same(i, m);
      if (all) {
        group_[i] = static_cast<std::uint32_t>(g);
        break;
      }
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (match[i] < 0)
      continue;
    Track &t = tracks[match[i]];
    const FrameKey key{frame.camera_id, frame.stamp, group_[i]};
    if (!t.boxed.counted(key)) {
      ++t.named_frames;
      t.boxed.add(key);
    }
    if (frame.stamp >= t.last_box) {
      t.last_box = frame.stamp;
      t.sight = Sight{frame.camera_id, frame.stamp, frame.image_w,
                      frame.image_h, frame.boxes[i].box};
    }
  }

  // A frame whose own bearings are unknown (rebuilt from a record of its
  // boxes) says where people were, not where nobody was.
  if (!std::isfinite(frame.bearing_left) || !std::isfinite(frame.bearing_right))
    return;
  // Negative: a confirmed track this frame looked at, near enough, that no box
  // covers: a box over its bearing whose feet allow it (the gate naming uses;
  // a person's box in front of a column does not keep the column named).
  for (std::size_t k = 0; k < tracks.size(); ++k) {
    Track &t = tracks[k];
    if (!t.confirmed ||
        !between(seen_[k].bearing, frame.bearing_left, frame.bearing_right,
                 0.0) ||
        seen_[k].range < params_.unboxed_near ||
        seen_[k].range >= params_.unboxed_far)
      continue;
    bool covered = false, spanned = false;
    for (std::size_t i = 0; i < n && !covered; ++i) {
      const bool over =
          between(seen_[k].bearing, frame.boxes[i].bearing_left,
                  frame.boxes[i].bearing_right, params_.cover_slack);
      spanned = spanned || over;
      covered = over && !(frame.boxes[i].foot_depression - seen_[k].depression >
                          params_.foot_slack);
    }
    if (covered) {
      t.unboxed = 0;
    } else if (++t.unboxed >= params_.unboxed_frames) {
      // Behind a nearer body's box it is hidden, not absent: its identity is
      // kept (`Track::hidden`) while its name goes; seen absent (no box over
      // it), its identity goes with its name.
      if (t.named(params_))
        t.hidden_at =
            spanned ? frame.stamp : -std::numeric_limits<double>::infinity();
      t.named_frames = 0;
    }
  }
}

} // namespace detection
