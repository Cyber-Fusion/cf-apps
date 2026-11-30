// Where Base is when a cloud or a camera frame was taken: GLIM's pose with its
// session, both from one /ayg_slam/status message, carried to the stamp by the
// estimator's relative motion (GLIM publishes after processing and may refuse a
// frame); without a usable GLIM pose, the estimator's odometry alone (pose
// session 0).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "detection/geometry.hpp"
#include "detection/params.hpp"

namespace detection {

/// A bounded history of stamped poses, interpolated at a time.
class PoseHistory {
public:
  /// Appends a sample; one older than the newest is dropped (a reordered
  /// message).
  void push(double t, const Pose &pose);
  /// The pose at `t`: interpolated between the samples around it, the newest
  /// held up to `extrapolate` s past it; nothing before the oldest or beyond
  /// that.
  std::optional<Pose> at(double t, double extrapolate) const;

private:
  static constexpr std::size_t kCapacity = 512; // 5 s of the estimator's 100 Hz
  struct Sample {
    double t;
    Pose pose;
  };
  const Sample &nth(std::size_t i) const { // 0 the oldest
    return samples_[(head_ + kCapacity - size_ + i) % kCapacity];
  }
  std::array<Sample, kCapacity> samples_{};
  std::size_t head_ = 0, size_ = 0; // head_: where the next sample goes
};

/// What GLIM's status says of its pose: vouched for (acquiring or tracking),
/// doubtful (corrupt: the last good pose is still carried), or ended (reset:
/// the session is over).
enum class SlamState : std::uint8_t { Usable = 0, Doubtful = 1, Ended = 2 };

/// Base's pose in the people frame at a time, and the GLIM session that frame
/// belongs to.
struct Placement {
  Pose base;
  /// GLIM's session (glim_odom), or 0 for the estimator's odom.
  std::uint32_t pose_session = 0;
};

/// The two pose inputs joined.
class PoseSource {
public:
  explicit PoseSource(const Params &params)
      : carry_(params.slam_carry), extrapolate_(params.pose_extrapolate) {}
  /// The estimator's odometry: Base in odom.
  void odom(double t, const Pose &base_in_odom) { odom_.push(t, base_in_odom); }
  /// One /ayg_slam/status message: Base in glim_odom at the pose's own stamp,
  /// its session, its state. A pose not usable is never taken; an ended
  /// session, or another session's status that is not usable, ends the one
  /// carried.
  void slam(double t, std::uint32_t session, SlamState state,
            const Pose &base_in_glim_odom);
  /// Base at `t`: in glim_odom when a usable GLIM pose within `slam_carry` s of
  /// `t` can be carried there by the estimator, else in odom; nothing without
  /// the estimator.
  std::optional<Placement> at(double t) const;
  /// The estimator's own pose at `t` (the robot's motion over a scan).
  std::optional<Pose> odom_at(double t) const {
    return odom_.at(t, extrapolate_);
  }

private:
  double carry_, extrapolate_;
  PoseHistory odom_;
  struct Slam {
    double t;
    std::uint32_t session;
    Pose pose;
  };
  std::optional<Slam> slam_; // the newest usable one of the current session
};

} // namespace detection
