#include "detection/pose_source.hpp"

#include <cmath>

namespace detection {

void PoseHistory::push(double t, const Pose &pose) {
  if (!std::isfinite(t) || (size_ && t <= nth(size_ - 1).t))
    return;
  samples_[head_] = {t, pose};
  head_ = (head_ + 1) % kCapacity;
  if (size_ < kCapacity)
    ++size_;
}

std::optional<Pose> PoseHistory::at(double t, double extrapolate) const {
  if (!size_ || !(t >= nth(0).t))
    return std::nullopt;
  const Sample &newest = nth(size_ - 1);
  if (t >= newest.t) {
    if (t - newest.t > extrapolate)
      return std::nullopt;
    return newest.pose;
  }
  // The first sample after t, by bisection over the ring.
  std::size_t lo = 0, hi = size_ - 1;
  while (lo + 1 < hi) {
    const std::size_t mid = (lo + hi) / 2;
    (nth(mid).t <= t ? lo : hi) = mid;
  }
  const Sample &a = nth(lo), &b = nth(hi);
  return interpolate(a.pose, b.pose, (t - a.t) / (b.t - a.t));
}

void PoseSource::slam(double t, std::uint32_t session, SlamState state,
                      const Pose &base_in_glim_odom) {
  const bool other = slam_ && slam_->session != session;
  if (state == SlamState::Ended || (other && state != SlamState::Usable)) {
    slam_.reset();
    return;
  }
  if (state != SlamState::Usable || !std::isfinite(t) ||
      (slam_ && !other && t <= slam_->t))
    return;
  slam_ = Slam{t, session, base_in_glim_odom};
}

std::optional<Placement> PoseSource::at(double t) const {
  const auto now = odom_.at(t, extrapolate_);
  if (!now)
    return std::nullopt;
  if (slam_ && std::abs(t - slam_->t) <= carry_) {
    if (const auto then = odom_.at(slam_->t, extrapolate_)) {
      // G(t) = G(tg) * E(tg)^-1 * E(t): GLIM's pose moved by what the estimator
      // measured since.
      return Placement{slam_->pose * then->inverse() * *now, slam_->session};
    }
  }
  return Placement{*now, 0};
}

} // namespace detection
