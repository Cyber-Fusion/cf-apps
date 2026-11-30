// Synthetic scenes for the tests: a floor, people as upright cylinders,
// furniture as boxes, all in Base (the mount is the identity), and named tracks
// built by hand.
#pragma once

#include <cmath>
#include <vector>

#include "detection/segment.hpp"
#include "detection/tracker.hpp"

namespace synthetic {

using detection::Point;

/// Base stands this high above the floor, m.
constexpr float kBaseHeight = 0.47f;

/// A ring floor from 0.8 to 8 m, every 5 cm along each of 360 rays.
inline void floor(std::vector<Point> &out, float slope_x = 0.0f) {
  for (int a = 0; a < 360; ++a) {
    const float th = static_cast<float>(a) * 3.14159265f / 180.0f;
    for (float r = 0.8f; r < 8.0f; r += 0.05f) {
      const float x = r * std::cos(th), y = r * std::sin(th);
      out.push_back({x, y, -kBaseHeight + slope_x * x, 0.0f});
    }
  }
}

/// A person at (x, y) in Base: a cylinder 0.4 m across, `height` tall, standing
/// `ground` m above the level floor.
inline void person(std::vector<Point> &out, float x, float y,
                   float height = 1.7f, float ground = 0.0f) {
  for (float h = 0.05f; h <= height; h += 0.05f)
    for (int k = 0; k < 12; ++k) {
      const float th = static_cast<float>(k) * 3.14159265f / 6.0f;
      out.push_back({x + 0.2f * std::cos(th), y + 0.2f * std::sin(th),
                     -kBaseHeight + ground + h, 0.0f});
    }
}

/// A box of furniture centred at (x, y), `w` by `d` and `h` high, its top and
/// sides sampled.
inline void furniture(std::vector<Point> &out, float x, float y, float w,
                      float d, float h) {
  for (float u = -w / 2; u <= w / 2; u += 0.05f)
    for (float v = -d / 2; v <= d / 2; v += 0.05f)
      out.push_back({x + u, y + v, -kBaseHeight + h, 0.0f});
  for (float z = 0.05f; z <= h; z += 0.05f)
    for (float u = -w / 2; u <= w / 2; u += 0.05f) {
      out.push_back({x + u, y - d / 2, -kBaseHeight + z, 0.0f});
      out.push_back({x + u, y + d / 2, -kBaseHeight + z, 0.0f});
    }
}

/// A confirmed track at (x, y) on the floor, named by `frames` frames, last
/// boxed at `last_box`.
inline detection::Track track(std::uint32_t id, double x, double y,
                                  double t, std::uint32_t frames = 2,
                                  double last_box = 0.0) {
  detection::Track tr;
  tr.id = id;
  tr.x = {x, y, 0.0, 0.0};
  tr.p[0][0] = tr.p[1][1] = 0.01;
  tr.p[2][2] = tr.p[3][3] = 0.1;
  tr.hits = 10;
  tr.recent = 0x1f;
  tr.confirmed = true;
  tr.born = tr.last_seen = tr.last_match = t;
  tr.named_frames = frames;
  tr.last_box = last_box;
  return tr;
}

} // namespace synthetic
