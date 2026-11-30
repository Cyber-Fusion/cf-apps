#include "detection/boxes.hpp"

#include <algorithm>
#include <cmath>

namespace detection {

CameraModel CameraModel::from_angles(std::uint32_t id, int width, int height,
                                     double f, double cx, double cy, double yaw,
                                     double pitch, double roll,
                                     const Vec3 &centre) {
  // R0: optical z along Base x, optical x along -Base y, optical y along -Base
  // z.
  const Quat optical{0.5, -0.5, 0.5, -0.5};
  CameraModel c;
  c.id = id;
  c.width = width;
  c.height = height;
  c.f = f;
  c.cx = cx;
  c.cy = cy;
  c.base_from_optical = {centre, Quat::about_z(yaw) * Quat::about_y(-pitch) *
                                     Quat::about_x(roll) * optical};
  return c;
}

CameraModel CameraModel::scaled(double scale) const {
  CameraModel c = *this;
  c.width = static_cast<int>(width * scale + 0.5);
  c.height = static_cast<int>(height * scale + 0.5);
  c.f = f * scale;
  c.cx = (cx + 0.5) * scale - 0.5;
  c.cy = (cy + 0.5) * scale - 0.5;
  return c;
}

Vec3 CameraModel::ray(double u, double v) const {
  const Vec3 b = base_from_optical.q.rotate({(u - cx) / f, (v - cy) / f, 1.0});
  const double n = std::sqrt(b.x * b.x + b.y * b.y + b.z * b.z);
  return {b.x / n, b.y / n, b.z / n};
}

double CameraModel::bearing(double u, double v) const {
  const Vec3 r = ray(u, v);
  return std::atan2(r.y, r.x);
}

void suppress(std::vector<Detection> &boxes, double iou) {
  std::size_t kept = 0;
  for (std::size_t i = 0; i < boxes.size(); ++i) {
    const Detection &b = boxes[i];
    const bool duplicate = std::any_of(
        boxes.begin(), boxes.begin() + kept, [&](const Detection &k) {
          const double ix =
              std::max(0.0f, std::min(b.x1, k.x1) - std::max(b.x0, k.x0));
          const double iy =
              std::max(0.0f, std::min(b.y1, k.y1) - std::max(b.y0, k.y0));
          const double inter = ix * iy;
          const double uni = (b.x1 - b.x0) * (b.y1 - b.y0) +
                             (k.x1 - k.x0) * (k.y1 - k.y0) - inter;
          return uni > 0 && inter / uni > iou;
        });
    if (!duplicate)
      boxes[kept++] = b;
  }
  boxes.resize(kept);
}

Frame frame_of(const CameraModel &camera, double stamp,
               std::span<const Detection> boxes, double scale) {
  Frame f;
  f.camera_id = camera.id;
  f.stamp = stamp;
  f.image_w = static_cast<std::uint32_t>(camera.width);
  f.image_h = static_cast<std::uint32_t>(camera.height);
  f.origin_x = camera.base_from_optical.t.x;
  f.origin_y = camera.base_from_optical.t.y;
  f.origin_z = camera.base_from_optical.t.z;
  // The frame's edges at its principal row: the leftmost pixel looks furthest
  // left.
  f.bearing_left = static_cast<float>(camera.bearing(0.0, camera.cy));
  f.bearing_right =
      static_cast<float>(camera.bearing(camera.width - 1.0, camera.cy));
  for (const Detection &d : boxes) {
    if (f.box_count == Frame::kMaxBoxes)
      break;
    // Back to the calibrated frame's pixels.
    const auto s = static_cast<float>(scale);
    const float left = d.x0 * s, top = d.y0 * s, right = d.x1 * s,
                bottom = d.y1 * s;
    const double v = (top + bottom) / 2.0;
    const Vec3 foot = camera.ray((left + right) / 2.0, bottom);
    const Vec3 head = camera.ray((left + right) / 2.0, top);
    f.boxes[f.box_count++] = {
        {left, top, right, bottom},
        d.score,
        static_cast<float>(camera.bearing(left, v)),
        static_cast<float>(camera.bearing(right, v)),
        static_cast<float>(std::atan2(-foot.z, std::hypot(foot.x, foot.y))),
        static_cast<float>(std::atan2(head.z, std::hypot(head.x, head.y)))};
  }
  return f;
}

} // namespace detection
