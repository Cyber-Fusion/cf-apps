#include "detection/tracker.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

namespace detection {

namespace {

/// The chi-square gate of two degrees of freedom at 0.999.
constexpr double kGate = 13.8;

void predict(Track &t, double dt, double q) {
  // F = [I dt I; 0 I]
  t.x[0] += dt * t.x[2];
  t.x[1] += dt * t.x[3];
  std::array<std::array<double, 4>, 4> fp{};
  for (int j = 0; j < 4; ++j) {
    fp[0][j] = t.p[0][j] + dt * t.p[2][j];
    fp[1][j] = t.p[1][j] + dt * t.p[3][j];
    fp[2][j] = t.p[2][j];
    fp[3][j] = t.p[3][j];
  }
  for (int i = 0; i < 4; ++i) {
    t.p[i][0] = fp[i][0] + dt * fp[i][2];
    t.p[i][1] = fp[i][1] + dt * fp[i][3];
    t.p[i][2] = fp[i][2];
    t.p[i][3] = fp[i][3];
  }
  // White acceleration.
  const double q2 = q * q, dt2 = dt * dt, dt3 = dt2 * dt / 2.0,
               dt4 = dt2 * dt2 / 4.0;
  for (int a = 0; a < 2; ++a) {
    t.p[a][a] += dt4 * q2;
    t.p[a][a + 2] += dt3 * q2;
    t.p[a + 2][a] += dt3 * q2;
    t.p[a + 2][a + 2] += dt2 * q2;
  }
}

double mahalanobis(const Track &t, double zx, double zy, double r) {
  const double s00 = t.p[0][0] + r * r, s11 = t.p[1][1] + r * r,
               s01 = t.p[0][1];
  const double det = s00 * s11 - s01 * s01;
  const double dx = zx - t.x[0], dy = zy - t.x[1];
  return (s11 * dx * dx - 2.0 * s01 * dx * dy + s00 * dy * dy) / det;
}

void update(Track &t, double zx, double zy, double r) {
  const double s00 = t.p[0][0] + r * r, s11 = t.p[1][1] + r * r,
               s01 = t.p[0][1];
  const double det = s00 * s11 - s01 * s01;
  const double si[2][2] = {{s11 / det, -s01 / det}, {-s01 / det, s00 / det}};
  double k[4][2];
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 2; ++j)
      k[i][j] = t.p[i][0] * si[0][j] + t.p[i][1] * si[1][j];
  const double y0 = zx - t.x[0], y1 = zy - t.x[1];
  for (int i = 0; i < 4; ++i)
    t.x[i] += k[i][0] * y0 + k[i][1] * y1;
  const auto p = t.p;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j)
      t.p[i][j] = p[i][j] - (k[i][0] * p[0][j] + k[i][1] * p[1][j]);
}

} // namespace

void FrameKeys::add(const FrameKey &key) {
  keys_[next_] = key;
  next_ = (next_ + 1) % kCapacity;
}

bool FrameKeys::counted(const FrameKey &key) const {
  return std::any_of(keys_.begin(), keys_.end(),
                     [&](const FrameKey &k) { return k.same_frame(key); });
}

void FrameKeys::merge(const FrameKeys &o) {
  // The union, oldest first, the newest `kCapacity` kept, in the order `add`
  // evicts.
  std::array<FrameKey, 2 * kCapacity> all{};
  std::size_t n = 0;
  const std::array<const std::array<FrameKey, kCapacity> *, 2> sources{
      &keys_, &o.keys_};
  for (const auto *keys : sources)
    for (const FrameKey &k : *keys)
      if (k.stamp >= 0.0 &&
          std::none_of(all.begin(), all.begin() + n, [&](const FrameKey &a) {
            return a.same_frame(k) && a.group == k.group;
          }))
        all[n++] = k;
  std::sort(
      all.begin(), all.begin() + n,
      [](const FrameKey &a, const FrameKey &b) { return a.stamp < b.stamp; });
  const std::size_t from = n > kCapacity ? n - kCapacity : 0;
  keys_ = {};
  for (std::size_t i = from; i < n; ++i)
    keys_[i - from] = all[i];
  next_ = (n - from) % kCapacity;
}

bool FrameKeys::apart(const FrameKeys &o) const {
  return std::any_of(keys_.begin(), keys_.end(), [&](const FrameKey &a) {
    return std::any_of(o.keys_.begin(), o.keys_.end(), [&](const FrameKey &b) {
      return a.same_frame(b) && a.group != b.group;
    });
  });
}

Tracker::Tracker(const Params &params) : params_(params) {
  dropped_.reserve(256);
  tracks_.reserve(256);
  human_.reserve(256);
}

void Tracker::clear() {
  tracks_.clear();
  dropped_.clear();
  started_ = false;
}

// A blob the size of a person; close by, the LiDAR's view ends lower, so a cut
// top is not asked to reach a head.
bool Tracker::human(const Blob &b) const {
  const double r = std::hypot(b.bx, b.by);
  const double reach = std::min(0.4 + 0.45 * r, params_.min_top);
  return b.major <= params_.max_major && b.minor <= params_.max_minor &&
         b.hmax >= std::max(reach, 0.4) && b.hmax <= params_.max_top &&
         b.hmin <= params_.max_bottom && b.cells >= 2;
}

bool Tracker::seen_empty(const Segmenter &seg, const Pose &base,
                         const Vec3 &at) const {
  const Vec3 b = base.inverse().apply(at);
  const double r = std::hypot(b.x, b.y);
  if (!(r >= 1.0 && r <= 6.0))
    return false;
  const auto occupied = [&](int ix, int iy) {
    const Cell *c = seg.at(ix, iy);
    return c && c->hmax >= 50;
  };
  const int steps = static_cast<int>(r / 0.05);
  for (int k = 2; k <= steps + 3; ++k) {
    const double d = k * 0.05;
    if (occupied(Segmenter::cell_of(b.x * d / r),
                 Segmenter::cell_of(b.y * d / r)))
      return false;
  }
  const int cx = Segmenter::cell_of(b.x), cy = Segmenter::cell_of(b.y);
  bool floor = false;
  for (int dx = -3; dx <= 3; ++dx)
    for (int dy = -3; dy <= 3; ++dy) {
      if (occupied(cx + dx, cy + dy))
        return false;
      floor = floor || (std::abs(dx) <= 2 && std::abs(dy) <= 2 &&
                        seg.floor_seen(cx + dx, cy + dy));
    }
  // Nothing there is not enough: an occluded or unscanned place returned
  // nothing either.
  return floor;
}

// Track-guided support: the columns within reach of a confirmed track's
// prediction (a person beside a desk is one object with it), for a while after
// its last match.
void Tracker::support(Track &tr, double t, const Pose &base,
                      const Segmenter &seg) {
  if (t - tr.last_match >= params_.support_for)
    return;
  const Vec3 b = base.inverse().apply({tr.x[0], tr.x[1], tr.z});
  const int cx = Segmenter::cell_of(b.x), cy = Segmenter::cell_of(b.y);
  double sx = 0, sy = 0, count = 0, top = 0;
  for (int dx = -4; dx <= 4; ++dx)
    for (int dy = -4; dy <= 4; ++dy) {
      const Cell *c = seg.at(cx + dx, cy + dy);
      if (!c || c->hmax <= 30)
        continue;
      const double px = (cx + dx + 0.5) * Segmenter::kCell,
                   py = (cy + dy + 0.5) * Segmenter::kCell;
      if (std::hypot(px - b.x, py - b.y) < params_.support_r) {
        sx += px;
        sy += py;
        count += 1;
        top = std::max(top, c->hmax / 100.0);
      }
    }
  if (count >= 3 && top > 0.6) {
    const Vec3 w = base.apply(
        {sx / count, sy / count, seg.floor().z(sx / count, sy / count)});
    update(tr, w.x, w.y, params_.meas * 2.0);
    tr.recent |= 1;
    tr.last_seen = t;
  }
}

void take_stride(Track &into, const Track &from) {
  // The interval of whichever strode last, whole: a stride's start never pairs
  // with another track's end.
  if (from.last_stride > into.last_stride) {
    into.last_stride = from.last_stride;
    into.striding_since = from.striding_since;
  }
}

bool Tracker::strides(const std::deque<std::array<double, 3>> &path,
                      double t) const {
  // A steady walk over the window: `unseen_m` from its oldest place to now,
  // spanning `unseen_span` s, no step between matches faster than a person
  // walks (a track hopping between columns), the way walked at most
  // `unseen_winding` times the distance made (a jittering column).
  if (!std::isfinite(params_.unseen_m) || path.size() < 2 ||
      t - path.front()[0] < params_.unseen_span)
    return false;
  const auto &a = path.front(), &b = path.back();
  const double made = std::hypot(b[1] - a[1], b[2] - a[2]);
  if (made < params_.unseen_m)
    return false;
  double walked = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double step =
        std::hypot(path[i][1] - path[i - 1][1], path[i][2] - path[i - 1][2]);
    if (step > params_.unseen_step +
                   params_.unseen_speed * (path[i][0] - path[i - 1][0]))
      return false;
    walked += step;
  }
  return walked <= params_.unseen_winding * made;
}

void Tracker::associate(double t, const Pose &base,
                        const std::vector<Blob> &blobs, const Segmenter &seg) {
  const double dt = started_ ? std::clamp(t - last_t_, 0.0, 0.5) : 0.1;
  started_ = true;
  last_t_ = t;
  human_.clear();
  for (const Blob &b : blobs)
    if (human(b))
      human_.push_back(&b);
  for (Track &tr : tracks_) {
    predict(tr, dt, params_.accel);
    // A coasting track's velocity decays: no runaway predictions.
    if (t - tr.last_seen > 0.3) {
      const double f = std::exp(-dt / 0.5);
      tr.x[2] *= f;
      tr.x[3] *= f;
    }
  }
  const std::size_t n = tracks_.size(), m = human_.size();
  auto &cost = assignment_.costs(n, m);
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t j = 0; j < m; ++j) {
      const Track &tr = tracks_[i];
      const Vec3 &at = human_[j]->at;
      const double md = mahalanobis(tr, at.x, at.y, params_.meas);
      if (std::hypot(at.x - tr.x[0], at.y - tr.x[1]) < params_.gate_m &&
          md < kGate)
        cost[i * m + j] = md;
    }
  const auto &match = assignment_.solve();
  used_.assign(m, 0);
  const std::uint32_t window = (1u << params_.confirm_window) - 1;
  for (std::size_t i = 0; i < n; ++i) {
    Track &tr = tracks_[i];
    tr.recent <<= 1;
    if (match[i] >= 0) {
      used_[match[i]] = 1;
      const Blob &b = *human_[match[i]];
      update(tr, b.at.x, b.at.y, params_.meas);
      tr.z = b.at.z;
      ++tr.hits;
      tr.recent |= 1;
      tr.last_seen = tr.last_match = t;
      while (!tr.path.empty() && t - tr.path.front()[0] > params_.walk_window)
        tr.path.pop_front();
      double travelled = 0.0;
      for (const auto &q : tr.path)
        travelled =
            std::max(travelled, std::hypot(tr.x[0] - q[1], tr.x[1] - q[2]));
      if (travelled >= params_.walk_m)
        tr.last_walk = t;
      tr.path.push_back({t, tr.x[0], tr.x[1]});
      if (strides(tr.path, t)) {
        if (!(tr.last_stride == tr.path[tr.path.size() - 2][0]))
          tr.striding_since = t;
        tr.last_stride = t;
      }
    } else if (tr.confirmed) {
      support(tr, t, base, seg);
    }
    if (!tr.confirmed && static_cast<std::uint32_t>(std::popcount(
                             tr.recent & window)) >= params_.confirm_hits)
      tr.confirmed = true;
  }
  for (std::size_t j = 0; j < m; ++j) {
    if (used_[j])
      continue;
    const Blob &b = *human_[j];
    Track tr;
    tr.id = next_++;
    tr.x = {b.at.x, b.at.y, 0.0, 0.0};
    tr.p[0][0] = tr.p[1][1] = 0.04;
    tr.p[2][2] = tr.p[3][3] = 1.0;
    tr.z = b.at.z;
    tr.hits = 1;
    tr.recent = 1;
    tr.born = tr.last_seen = tr.last_match = t;
    tracks_.push_back(tr);
  }
}

void Tracker::settle(const Pose &base, const Segmenter &seg) {
  const double t = last_t_;
  const std::size_t k = tracks_.size();
  gone_.assign(k, 0);
  // Ageing first: an unseen track whose place the LiDAR sees empty goes after
  // `free_after`; one hidden behind something coasts its full time (longer
  // while a person). An expiring track is no merge partner.
  for (std::size_t i = 0; i < k; ++i) {
    const Track &tr = tracks_[i];
    const double unseen = t - tr.last_seen;
    const double coast = tr.known(params_, t) || tr.hidden(params_, t)
                             ? params_.coast_named
                             : params_.coast;
    const bool keep = (!tr.confirmed && unseen < 0.25 && t - tr.born < 1.0) ||
                      (tr.confirmed && unseen < coast &&
                       !(unseen > params_.free_after &&
                         seen_empty(seg, base, {tr.x[0], tr.x[1], tr.z})));
    gone_[i] = !keep;
  }
  // Two confirmed tracks on one thing: the younger goes after three scans
  // running beside the same older track, its evidence kept by the older; never
  // two a camera boxed apart. The survivor is named, so the persons layer
  // never holds the merged one's person as an orphan.
  into_.assign(k, 0);
  for (std::size_t y = 0; y < k; ++y) {
    Track &young = tracks_[y];
    std::size_t partner = k;
    for (std::size_t o = 0; o < k && young.confirmed && !gone_[y]; ++o) {
      const Track &old = tracks_[o];
      if (o != y && old.confirmed && !gone_[o] &&
          (old.born < young.born ||
           (old.born == young.born && old.id < young.id)) &&
          !old.boxed.apart(young.boxed) &&
          std::hypot(old.x[0] - young.x[0], old.x[1] - young.x[1]) <
              params_.twin_m) {
        partner = o;
        break;
      }
    }
    if (partner == k) {
      young.near_id = young.near_scans = 0;
      continue;
    }
    Track &old = tracks_[partner];
    young.near_scans = young.near_id == old.id ? young.near_scans + 1 : 1;
    young.near_id = old.id;
    if (young.near_scans >= 3) {
      gone_[y] = 1;
      into_[y] = old.id;
      old.boxed.merge(young.boxed);
      old.named_frames = std::max(old.named_frames, young.named_frames);
      if (young.last_box > old.last_box) {
        old.last_box = young.last_box;
        old.sight = young.sight;
      }
      // Its walk too; the survivor's own path goes on (the two stood within
      // twin_m, so a walk measured from either is the same walk).
      old.last_walk = std::max(old.last_walk, young.last_walk);
      take_stride(old, young);
      // Hidden behind a nearer body: the survivor keeps that identity too.
      old.hidden_at = std::max(old.hidden_at, young.hidden_at);
    }
  }
  dropped_.clear();
  std::size_t w = 0;
  for (std::size_t i = 0; i < k; ++i) {
    if (!gone_[i])
      tracks_[w++] = tracks_[i];
    else
      dropped_.push_back(
          {tracks_[i].id,
           tracks_[i].known(params_, t) || tracks_[i].hidden(params_, t),
           tracks_[i].boxed,
           into_[i] ? std::optional<std::uint32_t>(into_[i]) : std::nullopt,
           tracks_[i].known(params_, t) || tracks_[i].unseen(params_, t)});
  }
  tracks_.resize(w);
}

} // namespace detection
