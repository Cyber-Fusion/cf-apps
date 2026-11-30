// The identity layer: who exists, apart from the tracker's track ids. A known
// track (named, boxed within
// `named_within`) binds to a person; a new known track continues an orphan
// person within reach; an orphan (its track lost) is held at its last place for
// `hold` s, released sooner where the cloud sees its floor empty; a person
// whose track is still there but no longer known (its name revoked or expired)
// is hidden, still bound, and shown again under the same id once its track is
// known again (a person a camera misses for a moment stays one person); a
// hidden person neither suppresses a twin nor merges; a known track beside a
// shown person is not a second person; two shown persons together for
// `merge_after` s are one. Never two that a camera boxed apart.
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "detection/geometry.hpp"
#include "detection/params.hpp"
#include "detection/tracker.hpp"

namespace detection {

/// A person this people session.
struct PersonState {
  std::uint32_t id = 0;
  /// On the floor in the people frame, m; over it, m/s, when `velocity_valid`.
  Vec3 at, velocity;
  bool velocity_valid = false;
  /// The track it follows, none while held.
  std::optional<std::uint32_t> track;
  double born = 0.0, last = 0.0;
  /// The older person it has been beside, and for how long, s.
  std::uint32_t together_id = 0;
  double together = 0.0;
  FrameKeys boxed;
  std::optional<Sight> sight;
  /// Published: its track known (false while its name has lapsed), or walking
  /// unnamed with `unseen_m` on.
  bool shown = true;
  /// Shown by the LiDAR's gait alone: no camera names its track now.
  bool unseen = false;
};

/// The persons of one people session.
class Persons {
public:
  explicit Persons(const Params &params);
  /// The tracks after a cloud at `t`, and those the tracker removed with it;
  /// `empty(at)` says whether the cloud sees that place empty (called on the
  /// step's thread, not kept).
  /// A person's separations pass to the track it binds, so the tracker never
  /// merges that track with someone the person was boxed apart from.
  void step(double t, std::vector<Track> &tracks,
            const std::vector<Dropped> &dropped,
            const std::function<bool(const Vec3 &)> &empty);
  const std::vector<PersonState> &persons() const { return persons_; }
  void clear();

private:
  Params params_;
  std::vector<PersonState> persons_;
  std::vector<char> gone_;
  std::uint32_t next_ = 1;
  bool started_ = false;
  double last_t_ = 0.0;
};

} // namespace detection
