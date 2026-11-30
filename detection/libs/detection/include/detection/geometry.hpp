// Rigid poses for the people pipeline: a position and a unit quaternion,
// composed, inverted, interpolated. Dependency-free, header-only.
#pragma once

#include <algorithm>
#include <cmath>

namespace detection {

/// A point or a vector, m.
struct Vec3 {
  double x = 0.0, y = 0.0, z = 0.0;
};

/// A unit quaternion.
struct Quat {
  double w = 1.0, x = 0.0, y = 0.0, z = 0.0;

  Quat operator*(const Quat &o) const {
    return {w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w};
  }
  Quat conjugate() const { return {w, -x, -y, -z}; }
  Vec3 rotate(const Vec3 &v) const {
    // v + 2 w (u x v) + 2 u x (u x v), u the vector part
    const double cx = y * v.z - z * v.y, cy = z * v.x - x * v.z,
                 cz = x * v.y - y * v.x;
    return {v.x + 2.0 * (w * cx + y * cz - z * cy),
            v.y + 2.0 * (w * cy + z * cx - x * cz),
            v.z + 2.0 * (w * cz + x * cy - y * cx)};
  }
  /// The heading: the rotation about +z of the rotated x axis.
  double yaw() const {
    return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  }
  static Quat about_z(double angle) {
    return {std::cos(angle / 2.0), 0.0, 0.0, std::sin(angle / 2.0)};
  }
  static Quat about_y(double angle) {
    return {std::cos(angle / 2.0), 0.0, std::sin(angle / 2.0), 0.0};
  }
  static Quat about_x(double angle) {
    return {std::cos(angle / 2.0), std::sin(angle / 2.0), 0.0, 0.0};
  }
};

/// A frame's pose in another: p_parent = q * p_child + t.
struct Pose {
  Vec3 t;
  Quat q;

  Vec3 apply(const Vec3 &p) const {
    const Vec3 r = q.rotate(p);
    return {r.x + t.x, r.y + t.y, r.z + t.z};
  }
  Pose operator*(const Pose &o) const { return {apply(o.t), q * o.q}; }
  Pose inverse() const {
    const Quat qi = q.conjugate();
    const Vec3 r = qi.rotate(t);
    return {{-r.x, -r.y, -r.z}, qi};
  }
};

/// Linear in position, spherical in orientation; `s` from 0 (a) to 1 (b).
inline Pose interpolate(const Pose &a, const Pose &b, double s) {
  Quat qb = b.q;
  double dot = a.q.w * qb.w + a.q.x * qb.x + a.q.y * qb.y + a.q.z * qb.z;
  if (dot < 0.0) {
    qb = {-qb.w, -qb.x, -qb.y, -qb.z};
    dot = -dot;
  }
  double ka = 1.0 - s, kb = s;
  if (dot < 0.9995) {
    const double theta = std::acos(std::clamp(dot, -1.0, 1.0));
    ka = std::sin(ka * theta) / std::sin(theta);
    kb = std::sin(kb * theta) / std::sin(theta);
  }
  Quat q{ka * a.q.w + kb * qb.w, ka * a.q.x + kb * qb.x, ka * a.q.y + kb * qb.y,
         ka * a.q.z + kb * qb.z};
  const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  q = {q.w / n, q.x / n, q.y / n, q.z / n};
  return {{a.t.x + s * (b.t.x - a.t.x), a.t.y + s * (b.t.y - a.t.y),
           a.t.z + s * (b.t.z - a.t.z)},
          q};
}

/// The smallest signed difference of two angles, rad.
inline double angle_diff(double a, double b) {
  return std::remainder(a - b, 2.0 * M_PI);
}

} // namespace detection
