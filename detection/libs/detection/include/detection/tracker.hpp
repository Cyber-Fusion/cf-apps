// The LiDAR-first tracker: every human-sized object above the floor, tracked in
// the people frame at the cloud rate (a constant-velocity Kalman filter, a
// Mahalanobis-gated global assignment, 3-of-5 birth, track-guided support
// beside furniture, twins merged unless a camera boxed them apart, coasting cut
// short where the LiDAR sees the place empty). A cloud is two calls:
// `associate`, then the camera frames (`Evidence`), then `settle`, so a pair
// boxed apart by this cloud's frames is never merged by it. Each track carries
// its camera evidence, which `Persons` reads.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <vector>

#include "detection/assignment.hpp"
#include "detection/geometry.hpp"
#include "detection/params.hpp"
#include "detection/segment.hpp"

namespace detection {

/// A camera's box of a track: what the viewer draws on that camera's preview.
struct Sight {
  std::uint32_t camera_id = 0;
  /// The frame's stamp, s.
  double stamp = 0.0;
  std::uint32_t image_w = 0, image_h = 0;
  /// x0 y0 x1 y1, px of that image.
  std::array<float, 4> box{};
};

/// One box of one processed frame: the frame by its camera and stamp, and the
/// box's group (boxes of one person share a group).
struct FrameKey {
  std::uint32_t camera_id = 0;
  double stamp = -1.0;
  std::uint32_t group = 0;
  bool same_frame(const FrameKey &o) const {
    return stamp >= 0.0 && camera_id == o.camera_id &&
           std::abs(stamp - o.stamp) < 1e-6;
  }
};

/// The frames that boxed something lately, newest kept.
class FrameKeys {
public:
  void add(const FrameKey &key);
  /// Whether a box of this frame is already counted.
  bool counted(const FrameKey &key) const;
  /// Whether one frame boxed this and `o` as two people.
  bool apart(const FrameKeys &o) const;
  /// Takes `o`'s keys in too (a twin merged into this track keeps its
  /// separations).
  void merge(const FrameKeys &o);
  const std::array<FrameKey, 8> &keys() const { return keys_; }

private:
  static constexpr std::size_t kCapacity = 8;
  std::array<FrameKey, kCapacity> keys_{};
  std::size_t next_ = 0;
};

/// One tracked object and the camera's word on it.
struct Track {
  std::uint32_t id = 0;
  /// x, y, vx, vy in the people frame, and its covariance.
  std::array<double, 4> x{};
  std::array<std::array<double, 4>, 4> p{};
  /// The floor's height under it in the people frame, m.
  double z = 0.0;
  std::uint32_t hits = 0;
  /// Bit history of the last scans, 1 matched.
  std::uint32_t recent = 0;
  bool confirmed = false;
  double born = 0.0, last_seen = 0.0, last_match = 0.0;
  /// The older track it has been beside, and for how many scans running.
  std::uint32_t near_id = 0, near_scans = 0;

  /// Frames that boxed it since it was last unnamed; frames running that looked
  /// at it without one.
  std::uint32_t named_frames = 0, unboxed = 0;
  double last_box = -std::numeric_limits<double>::infinity();
  /// Its matched places of the last `walk_window` s, and when it last walked
  /// (travelled `walk_m` within them): a person followed out of the cameras'
  /// view keeps their name while they walk.
  std::deque<std::array<double, 3>> path;
  double last_walk = -std::numeric_limits<double>::infinity();
  /// When it last strode (a steady walk over the window), and since when it
  /// has strode on every match (an unseen person once `unseen_for` s).
  double last_stride = -std::numeric_limits<double>::infinity();
  double striding_since = std::numeric_limits<double>::infinity();
  FrameKeys boxed;
  std::optional<Sight> sight;
  /// When frames took its name while a nearer body's box spanned its bearing
  /// (hidden there, not seen absent).
  double hidden_at = -std::numeric_limits<double>::infinity();

  bool named(const Params &params) const {
    return named_frames >= params.name_frames;
  }
  /// Named and boxed within `named_within` of `now`: a person, for the persons
  /// layer.
  bool known(const Params &params, double now) const {
    return confirmed && named(params) &&
           now - std::max(last_box, last_walk) < params.named_within;
  }
  /// Its name taken while hidden behind a nearer body, within `named_within`
  /// of then, until it is named again (a first box back is not yet its name):
  /// not shown, but its identity kept (it coasts as a person; lost, its person
  /// is held).
  bool hidden(const Params &params, double now) const {
    return confirmed && !named(params) && now - hidden_at < params.named_within;
  }
  /// Not known but walking: an unseen person (`unseen_m`, off by default).
  bool unseen(const Params &params, double now) const {
    return std::isfinite(params.unseen_m) && confirmed && !known(params, now) &&
           now - last_stride < params.unseen_hold &&
           last_stride - striding_since >= params.unseen_for;
  }
};

/// A merged track's stride into the survivor's: the interval of whichever
/// strode last, its start and end together.
void take_stride(Track &into, const Track &from);

/// A track `settle` removed, and whether it was a person then (a person whose
/// track was lost is held, as is one hidden behind a nearer body
/// (`Track::hidden`); one whose name had lapsed is not).
struct Dropped {
  std::uint32_t id;
  bool known;
  /// Its frame keys, the last cloud's frames included: an orphan keeps its
  /// separations.
  FrameKeys boxed;
  /// The track it was merged into (a twin on one thing), none when it was lost:
  /// its person goes on with the survivor's, never held as an orphan.
  std::optional<std::uint32_t> into;
  /// Whether its person was shown then (known, or walking unseen): a person
  /// held hidden (`Track::hidden`) stays hidden as an orphan.
  bool shown = true;
};

/// The tracks of the people frame, one cloud at a time.
class Tracker {
public:
  explicit Tracker(const Params &params);
  /// A cloud at `t`: predicts, matches `blobs` (from `seg.blobs(base)`, `seg`
  /// holding the same cloud), supports, confirms and gives birth; `base` is
  /// Base in the people frame at `t`.
  void associate(double t, const Pose &base, const std::vector<Blob> &blobs,
                 const Segmenter &seg);
  /// The same cloud, after its camera frames: merges twins and ages the tracks
  /// out.
  void settle(const Pose &base, const Segmenter &seg);
  /// Whether the LiDAR sees the floor at (x, y, z) of the people frame empty in
  /// the current cloud, 1 to 6 m out: the floor returned near it, and no column
  /// of 0.5 m or more stands within 0.3 m of it nor on the line of sight.
  bool seen_empty(const Segmenter &seg, const Pose &base, const Vec3 &at) const;
  /// Whether a track's matched places (time, x, y) up to `t` are a steady walk
  /// (an unseen person's stride).
  bool strides(const std::deque<std::array<double, 3>> &path, double t) const;
  /// The tracks the last `settle` removed.
  const std::vector<Dropped> &dropped() const { return dropped_; }
  std::vector<Track> &tracks() { return tracks_; }
  const std::vector<Track> &tracks() const { return tracks_; }
  /// The time of the last cloud.
  double time() const { return last_t_; }
  void clear();

private:
  bool human(const Blob &b) const;
  void support(Track &tr, double t, const Pose &base, const Segmenter &seg);

  Params params_;
  std::vector<Track> tracks_;
  std::uint32_t next_ = 1;
  bool started_ = false;
  double last_t_ = 0.0;
  Assignment assignment_;
  std::vector<const Blob *> human_;
  std::vector<char> used_, gone_;
  /// The survivor each track merged into this cloud, 0 for none.
  std::vector<std::uint32_t> into_;
  std::vector<Dropped> dropped_;
};

} // namespace detection
