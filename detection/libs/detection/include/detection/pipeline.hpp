// The people pipeline, whole: a cloud, the poses and the camera frames in, the
// persons of the current people session out (ayg_msgs/People v2's content). One
// instance belongs to one thread: the ROS node's (the app's src/detection).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "detection/evidence.hpp"
#include "detection/params.hpp"
#include "detection/persons.hpp"
#include "detection/pose_source.hpp"
#include "detection/segment.hpp"
#include "detection/tracker.hpp"

namespace detection {

/// One person as published (posture is not judged: UNKNOWN).
struct Person {
  std::uint32_t id = 0;
  /// On the floor in the people frame, m; over it, m/s, when `velocity_valid`.
  Vec3 position, velocity;
  bool velocity_valid = false;
  /// The freshest camera box, if any.
  std::optional<Sight> sight;
  /// Shown by the LiDAR's gait alone, no camera naming it now (`unseen_m`).
  bool unseen = false;
};

/// What one step publishes.
struct Result {
  /// False when no step ran (a cloud of too few returns, or no pose at its
  /// stamp): nothing else is meaningful then.
  bool stepped = false;
  /// The cloud's stamp the persons are placed at, s.
  double stamp = 0.0;
  std::uint32_t session = 0;
  /// GLIM's session (glim_odom), or 0 for the estimator's odom.
  std::uint32_t pose_session = 0;
  /// Base in the people frame at the cloud's stamp.
  Pose base;
  /// The nearest `kMaxPeople` persons to Base.
  std::vector<Person> people;
};

/// The producer's health (ayg_msgs/People's HEALTH_* and FAULT_*).
struct Health {
  enum class State : std::uint8_t { Ready = 0, Degraded = 1, Suspended = 2 };
  static constexpr std::uint32_t kNoEngine = 1, kNoCamera = 2, kNoPose = 4,
                                 kNoCloud = 8;
  State state = State::Suspended;
  std::uint32_t faults = 0;
};

/// The pipeline.
class Pipeline {
public:
  static constexpr std::size_t kMaxPeople = 32;
  static constexpr std::size_t kMaxPendingFrames = 8;

  /// `first_session` numbers the first people session; each later one is the
  /// next number.
  Pipeline(const Params &params, std::uint32_t first_session);
  Pipeline(const Pipeline &) = delete;
  Pipeline &operator=(const Pipeline &) = delete;

  void odom(double t, const Pose &base_in_odom) {
    poses_.odom(t, base_in_odom);
  }
  void slam(double t, std::uint32_t session, SlamState state,
            const Pose &base_in_glim_odom) {
    poses_.slam(t, session, state, base_in_glim_odom);
  }
  /// A processed camera frame, applied at the next step; `now` its receive time
  /// (health). The oldest pending frame is dropped past `kMaxPendingFrames`.
  void frame(const Frame &frame, double now);
  /// One cloud stamped `stamp` (its returns in lidar_link, `t` after the
  /// stamp), received at `now`.
  const Result &step(double stamp, std::span<const Point> cloud, double now);
  /// The pending frames applied now, against the tracks as the last cloud left
  /// them (the tracker does not move), and the persons again: a box reaches
  /// /detection/people without waiting for the next cloud. Nothing (not
  /// `stepped`) without a cloud step in the last 0.5 s of receive time `now`.
  const Result &apply_frames(double now);
  /// lidar_link in Base, once known: until then no cloud is placed (NO_CLOUD).
  void mount(const Pose &mount) {
    params_.mount = mount;
    segmenter_.mount(mount);
  }
  /// Whether the detector's engine is loaded (NO_ENGINE otherwise).
  void engine(bool loaded) { engine_ = loaded; }
  /// The health at receive time `now`: SUSPENDED when no step ran for 0.5 s.
  Health health(double now) const;

private:
  /// The pending frames judged against the tracks at `tracks_t`, then dropped.
  void apply_pending(double tracks_t);
  /// result_ from the persons, placed at `stamp`.
  void fill_result(double stamp);

  Params params_;

  PoseSource poses_;
  Segmenter segmenter_;
  Tracker tracker_;
  Evidence evidence_;
  Persons persons_;
  std::array<Frame, kMaxPendingFrames> pending_{};
  std::size_t pending_count_ = 0;
  Result result_;
  Pose base_now_;
  std::uint32_t session_;
  std::optional<std::uint32_t> pose_session_; // of the last step
  bool engine_ = false;
  // Receive times: the last step, the last cloud with enough returns, the last
  // frame.
  std::optional<double> last_step_, last_cloud_, last_frame_;
  bool last_placed_ = false;
  std::optional<double> last_stamp_; // of the last cloud step
  const std::vector<Dropped> none_;  // no track removed by a frame
};

} // namespace detection
