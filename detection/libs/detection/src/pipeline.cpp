#include "detection/pipeline.hpp"

#include <algorithm>
#include <cmath>

namespace detection {

Pipeline::Pipeline(const Params &params, std::uint32_t first_session)
    : params_(params), poses_(params_), segmenter_(params_), tracker_(params_),
      evidence_(params_), persons_(params_), session_(first_session) {
  result_.people.reserve(2 * kMaxPeople);
}

void Pipeline::frame(const Frame &frame, double now) {
  last_frame_ = now;
  if (pending_count_ == kMaxPendingFrames) {
    std::move(pending_.begin() + 1, pending_.end(), pending_.begin());
    --pending_count_;
  }
  pending_[pending_count_++] = frame;
}

const Result &Pipeline::step(double stamp, std::span<const Point> cloud,
                             double now) {
  result_.stepped = false;
  result_.people.clear();
  if (!params_.mount)
    return result_; // the cloud cannot be placed: NO_CLOUD
  // The robot's motion over the scan, from the estimator alone (deskew).
  double span = 0.0;
  for (const Point &p : cloud)
    if (std::isfinite(p.t))
      span = std::max(span, static_cast<double>(p.t));
  span = std::min(span, 0.2);
  Pose motion;
  const auto start = poses_.odom_at(stamp), end = poses_.odom_at(stamp + span);
  if (span > 0.0 && start && end)
    motion = start->inverse() * *end;
  else
    span = 0.0;
  segmenter_.load(cloud, motion, span);
  if (segmenter_.points() < params_.min_cloud_points)
    return result_;
  last_cloud_ = now;
  const auto placed = poses_.at(stamp);
  last_placed_ = placed.has_value();
  if (!placed) {
    pending_count_ = 0;
    return result_;
  }
  last_step_ = now;
  result_.stepped = true;
  // A change of pose source or GLIM session starts a people session: ids never
  // cross it.
  if (pose_session_ && *pose_session_ != placed->pose_session) {
    ++session_;
    tracker_.clear();
    persons_.clear();
  }
  pose_session_ = placed->pose_session;
  base_now_ = placed->base;

  segmenter_.bin();
  tracker_.associate(stamp, base_now_, segmenter_.blobs(base_now_), segmenter_);
  apply_pending(stamp);
  tracker_.settle(base_now_, segmenter_);
  persons_.step(stamp, tracker_.tracks(), tracker_.dropped(),
                [this](const Vec3 &at) {
                  return tracker_.seen_empty(segmenter_, base_now_, at);
                });

  last_stamp_ = stamp;
  fill_result(stamp);
  return result_;
}

void Pipeline::apply_pending(double tracks_t) {
  // The frames since the last cloud, oldest first, each judged at its own stamp
  // and pose, in the session the tracks are in.
  std::sort(pending_.begin(),
            pending_.begin() + static_cast<std::ptrdiff_t>(pending_count_),
            [](const Frame &a, const Frame &b) { return a.stamp < b.stamp; });
  for (std::size_t i = 0; i < pending_count_; ++i) {
    const auto then = poses_.at(pending_[i].stamp);
    if (then && pose_session_ && then->pose_session == *pose_session_)
      evidence_.apply(pending_[i], tracker_.tracks(), tracks_t, then->base);
  }
  pending_count_ = 0;
}

const Result &Pipeline::apply_frames(double now) {
  result_.stepped = false;
  result_.people.clear();
  if (!last_stamp_ || !last_step_ || now - *last_step_ > 0.5 ||
      pending_count_ == 0)
    return result_;
  apply_pending(*last_stamp_);
  persons_.step(*last_stamp_, tracker_.tracks(), none_, [this](const Vec3 &at) {
    return tracker_.seen_empty(segmenter_, base_now_, at);
  });
  result_.stepped = true;
  fill_result(*last_stamp_);
  return result_;
}

void Pipeline::fill_result(double stamp) {
  result_.stamp = stamp;
  result_.session = session_;
  result_.pose_session = pose_session_.value_or(0);
  result_.base = base_now_;
  for (const PersonState &p : persons_.persons())
    if (p.shown)
      result_.people.push_back(
          {p.id, p.at, p.velocity, p.velocity_valid, p.sight, p.unseen});
  if (result_.people.size() > kMaxPeople) {
    const auto distance = [&](const Person &p) {
      return std::hypot(p.position.x - base_now_.t.x,
                        p.position.y - base_now_.t.y);
    };
    std::nth_element(result_.people.begin(),
                     result_.people.begin() + kMaxPeople, result_.people.end(),
                     [&](const Person &a, const Person &b) {
                       return distance(a) < distance(b);
                     });
    result_.people.resize(kMaxPeople);
  }
}

Health Pipeline::health(double now) const {
  Health h;
  const auto stale = [now](const std::optional<double> &t, double limit) {
    return !t || now - *t > limit;
  };
  if (!engine_)
    h.faults |= Health::kNoEngine;
  else if (stale(last_frame_, 1.0))
    h.faults |= Health::kNoCamera;
  if (stale(last_cloud_, 0.5))
    h.faults |= Health::kNoCloud;
  else if (!last_placed_)
    h.faults |= Health::kNoPose;
  h.state = stale(last_step_, 0.5) ? Health::State::Suspended
            : h.faults             ? Health::State::Degraded
                                   : Health::State::Ready;
  return h;
}

} // namespace detection
