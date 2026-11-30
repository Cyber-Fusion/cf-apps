#include "detection/segment.hpp"

#include <algorithm>
#include <cmath>

namespace detection {

namespace {

// Least squares z = a x + b y + c by the normal equations (Cramer's rule).
struct Sums {
  double sxx = 0, sxy = 0, sx = 0, syy = 0, sy = 0, n = 0, sxz = 0, syz = 0,
         sz = 0;
  void add(const Vec3 &q) {
    sxx += q.x * q.x;
    sxy += q.x * q.y;
    sx += q.x;
    syy += q.y * q.y;
    sy += q.y;
    n += 1.0;
    sxz += q.x * q.z;
    syz += q.y * q.z;
    sz += q.z;
  }
};

double det3(const double m[3][3]) {
  return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
         m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
         m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

bool solve(const Sums &s, Floor &out) {
  const double m[3][3] = {
      {s.sxx, s.sxy, s.sx}, {s.sxy, s.syy, s.sy}, {s.sx, s.sy, s.n}};
  const double r[3] = {s.sxz, s.syz, s.sz};
  const double d = det3(m);
  if (std::abs(d) < 1e-9)
    return false;
  double k[3];
  for (int col = 0; col < 3; ++col) {
    double mk[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        mk[i][j] = j == col ? r[i] : m[i][j];
    k[col] = det3(mk) / d;
  }
  out = {k[0], k[1], k[2]};
  return true;
}

void centre(std::int32_t idx, double &cx, double &cy) {
  cx = (idx / Segmenter::kN - Segmenter::kOff + 0.5) * Segmenter::kCell;
  cy = (idx % Segmenter::kN - Segmenter::kOff + 0.5) * Segmenter::kCell;
}

} // namespace

Segmenter::Segmenter(const Params &params)
    : params_(params), grid_(static_cast<std::size_t>(kN) * kN),
      label_(static_cast<std::size_t>(kN) * kN, -2),
      floor_seen_(static_cast<std::size_t>(kN) * kN, 0) {
  base_.reserve(65536);
  near_.reserve(65536);
  zs_.reserve(65536);
  used_.reserve(8192);
  floor_used_.reserve(static_cast<std::size_t>(kN) * kN);
  stack_.reserve(8192);
  members_.reserve(8192);
  blobs_.reserve(256);
}

void Segmenter::load(std::span<const Point> cloud, const Pose &motion,
                     double span) {
  const Pose mount = params_.mount.value_or(Pose{});
  base_.clear();
  // The motion over the scan as a planar rate: at 1 rad/s a column 3 m out
  // skews by about 15 cm.
  const double yaw = motion.q.yaw();
  const bool still =
      span <= 0.0 || (std::abs(yaw) < 1e-6 && std::abs(motion.t.x) < 1e-6 &&
                      std::abs(motion.t.y) < 1e-6);
  for (const Point &p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      continue;
    Vec3 b = mount.apply({p.x, p.y, p.z});
    if (!still && std::isfinite(p.t)) {
      const double f = p.t / span;
      const double c = std::cos(f * yaw), s = std::sin(f * yaw);
      b = {c * b.x - s * b.y + f * motion.t.x,
           s * b.x + c * b.y + f * motion.t.y, b.z};
    }
    base_.push_back(b);
  }
}

void Segmenter::fit_floor() {
  near_.clear();
  zs_.clear();
  for (const Vec3 &p : base_) {
    const double r = std::hypot(p.x, p.y);
    if (r >= 0.8 && r < 6.0) {
      near_.push_back(p);
      zs_.push_back(p.z);
    }
  }
  floor_ = {0.0, 0.0, params_.floor_z_default};
  if (zs_.size() < 100)
    return;
  // Seeded at the 5th percentile of the heights, refitted in narrowing bands.
  const std::size_t k = zs_.size() / 20;
  std::nth_element(zs_.begin(), zs_.begin() + static_cast<std::ptrdiff_t>(k),
                   zs_.end());
  Floor plane{0.0, 0.0, zs_[k]};
  for (const double band : {0.15, 0.06, 0.04}) {
    Sums s;
    for (const Vec3 &q : near_)
      if (std::abs(q.z - plane.z(q.x, q.y)) < band)
        s.add(q);
    if (s.n < 50)
      break;
    Floor fitted;
    if (solve(s, fitted))
      plane = fitted;
  }
  floor_ = plane;
}

void Segmenter::bin() {
  fit_floor();
  for (const std::int32_t i : used_) {
    grid_[i] = Cell{};
    label_[i] = -2;
  }
  used_.clear();
  for (const std::int32_t i : floor_used_)
    floor_seen_[i] = 0;
  floor_used_.clear();
  for (const Vec3 &p : base_) {
    const double r = std::hypot(p.x, p.y);
    if (!(r >= 0.3 && r <= 10.0) || (std::abs(p.x) < params_.body_half_x &&
                                     std::abs(p.y) < params_.body_half_y))
      continue;
    const double h = p.z - floor_.z(p.x, p.y);
    const int i = cell_of(p.x) + kOff, j = cell_of(p.y) + kOff;
    if (i < 0 || j < 0 || i >= kN || j >= kN)
      continue;
    const std::int32_t idx = i * kN + j;
    if (std::abs(h) < 0.08) {
      if (!floor_seen_[idx]) {
        floor_seen_[idx] = 1;
        floor_used_.push_back(idx);
      }
      continue;
    }
    if (!(h >= 0.08 && h <= 2.5))
      continue;
    const auto hc = static_cast<std::uint8_t>(
        std::clamp(std::round(h * 100.0), 0.0, 255.0));
    Cell &c = grid_[idx];
    if (c.n == 0)
      used_.push_back(idx);
    if (c.n < 65535)
      ++c.n;
    c.hmin = std::min(c.hmin, hc);
    c.hmax = std::max(c.hmax, hc);
  }
}

void Segmenter::collect(std::int32_t seed, int link, std::int32_t id) {
  stack_.clear();
  members_.clear();
  stack_.push_back(seed);
  label_[seed] = id;
  while (!stack_.empty()) {
    const std::int32_t k = stack_.back();
    stack_.pop_back();
    members_.push_back(k);
    const int ki = k / kN, kj = k % kN;
    for (int i = std::max(0, ki - link); i <= std::min(kN - 1, ki + link); ++i)
      for (int j = std::max(0, kj - link); j <= std::min(kN - 1, kj + link);
           ++j) {
        const std::int32_t q = i * kN + j;
        if (label_[q] == -1) {
          label_[q] = id;
          stack_.push_back(q);
        }
      }
  }
}

Blob Segmenter::shape(const Pose &base) const {
  // The shape: the members' principal extents (a uniform segment's sqrt(12
  // var), plus a cell).
  const double n = static_cast<double>(members_.size());
  double mx = 0, my = 0, hmax = 0, hmin = 9;
  for (const std::int32_t k : members_) {
    double cx, cy;
    centre(k, cx, cy);
    mx += cx;
    my += cy;
    hmax = std::max(hmax, grid_[k].hmax / 100.0);
    hmin = std::min(hmin, grid_[k].hmin / 100.0);
  }
  mx /= n;
  my /= n;
  double sxx = 0, syy = 0, sxy = 0;
  for (const std::int32_t k : members_) {
    double cx, cy;
    centre(k, cx, cy);
    sxx += (cx - mx) * (cx - mx);
    syy += (cy - my) * (cy - my);
    sxy += (cx - mx) * (cy - my);
  }
  sxx /= n;
  syy /= n;
  sxy /= n;
  const double tr = sxx + syy, det = sxx * syy - sxy * sxy;
  const double l1 = tr / 2.0 + std::sqrt(std::max(tr * tr / 4.0 - det, 0.0));
  const double l2 = std::max(tr - l1, 0.0);
  Blob b;
  b.bx = mx;
  b.by = my;
  b.at = base.apply({mx, my, floor_.z(mx, my)});
  b.major = std::sqrt(12.0 * l1) + kCell;
  b.minor = std::sqrt(12.0 * l2) + kCell;
  b.hmax = hmax;
  b.hmin = hmin;
  b.cells = static_cast<int>(members_.size());
  return b;
}

const std::vector<Blob> &Segmenter::blobs(const Pose &base) {
  blobs_.clear();
  // Only the columns reaching the torso band take part (a desk or a chair seat
  // stays out, so a person beside one is their own object).
  for (const std::int32_t idx : used_) {
    double cx, cy;
    centre(idx, cx, cy);
    const double lo = std::hypot(cx, cy) < 1.0 ? kBandNear : kBand;
    label_[idx] = grid_[idx].hmax / 100.0 < lo ? -2 : -1;
  }
  std::int32_t next = 0;
  for (const std::int32_t seed : used_) {
    if (label_[seed] != -1)
      continue;
    collect(seed, kLink, next++);
    Blob b = shape(base);
    if (b.major <= params_.max_major && b.minor <= params_.max_minor) {
      blobs_.push_back(b);
      continue;
    }
    // Too large to be one person: a person beside furniture is joined to it
    // only across a gap, so the columns are joined again adjacent only (a
    // person alone stays whole at kLink, their legs one).
    parts_ = members_;
    for (const std::int32_t k : parts_)
      label_[k] = -1;
    for (const std::int32_t part : parts_) {
      if (label_[part] != -1)
        continue;
      collect(part, 1, next++);
      blobs_.push_back(shape(base));
    }
  }
  return blobs_;
}

} // namespace detection
