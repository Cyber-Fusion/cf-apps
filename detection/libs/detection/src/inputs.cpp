#include "detection/inputs.hpp"

#include <cmath>
#include <cstring>
#include <limits>

#include <nlohmann/json.hpp>

namespace detection {

std::string decode_cloud(const CloudLayout &layout,
                         std::span<const std::uint8_t> data, double stamp,
                         std::vector<Point> &out) {
  out.clear();
  if (layout.big_endian)
    return "a big-endian cloud";
  if (layout.x < 0 || layout.y < 0 || layout.z < 0)
    return "a cloud without float32 x, y and z";
  const auto inside = [&](int offset, int size) {
    return offset < 0 ||
           static_cast<std::uint64_t>(offset) + size <= layout.point_step;
  };
  if (!inside(layout.x, 4) || !inside(layout.y, 4) || !inside(layout.z, 4) ||
      !inside(layout.timestamp, 8))
    return "a field outside the point";
  if (static_cast<std::uint64_t>(layout.width) * layout.point_step >
          layout.row_step ||
      static_cast<std::uint64_t>(layout.row_step) * layout.height > data.size())
    return "rows beyond the data";
  out.resize(static_cast<std::size_t>(layout.width) * layout.height);
  std::size_t k = 0;
  for (std::uint32_t row = 0; row < layout.height; ++row)
    for (std::uint32_t col = 0; col < layout.width; ++col) {
      const std::uint8_t *p = data.data() +
                              static_cast<std::size_t>(row) * layout.row_step +
                              static_cast<std::size_t>(col) * layout.point_step;
      Point &q = out[k++];
      std::memcpy(&q.x, p + layout.x, 4);
      std::memcpy(&q.y, p + layout.y, 4);
      std::memcpy(&q.z, p + layout.z, 4);
      double t = stamp;
      if (layout.timestamp >= 0)
        std::memcpy(&t, p + layout.timestamp, 8);
      // The difference in double first: absolute stamps lose milliseconds in a
      // float.
      q.t = static_cast<float>(t - stamp);
    }
  return {};
}

std::optional<SlamStatus> parse_slam_status(const std::string &text) {
  const auto doc = nlohmann::json::parse(text, nullptr, false);
  if (doc.is_discarded() || !doc.is_object())
    return std::nullopt;
  const auto get = [&](const char *key) -> const nlohmann::json * {
    const auto it = doc.find(key);
    return it == doc.end() ? nullptr : &*it;
  };
  const auto *version = get("version"), *session = get("session"),
             *state = get("state"), *stamp = get("pose_stamp"),
             *pose = get("pose");
  if (!version || !version->is_number_unsigned() ||
      version->get<std::uint64_t>() != 1 || !session ||
      !session->is_number_unsigned() || !state || !state->is_string() ||
      !stamp || !stamp->is_number() || !pose || !pose->is_object())
    return std::nullopt;
  const auto id = session->get<std::uint64_t>();
  if (id == 0 || id > std::numeric_limits<std::uint32_t>::max())
    return std::nullopt;
  SlamStatus s;
  s.session = static_cast<std::uint32_t>(id);
  const auto word = state->get<std::string>();
  if (word == "acquiring" || word == "tracking")
    s.state = SlamState::Usable;
  else if (word == "corrupt")
    s.state = SlamState::Doubtful;
  else if (word == "reset")
    s.state = SlamState::Ended;
  else
    return std::nullopt;
  s.pose_stamp = stamp->get<double>();
  double v[7];
  const char *keys[7] = {"x", "y", "z", "qw", "qx", "qy", "qz"};
  for (int k = 0; k < 7; ++k) {
    const auto it = pose->find(keys[k]);
    if (it == pose->end() || !it->is_number() ||
        !std::isfinite(it->get<double>()))
      return std::nullopt;
    v[k] = it->get<double>();
  }
  const double norm =
      std::sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5] + v[6] * v[6]);
  if (!std::isfinite(s.pose_stamp) || std::abs(norm - 1.0) > 1e-3)
    return std::nullopt;
  s.pose = {{v[0], v[1], v[2]},
            {v[3] / norm, v[4] / norm, v[5] / norm, v[6] / norm}};
  return s;
}

std::optional<std::size_t> next_camera(std::span<const double> newest,
                                       std::span<const double> used,
                                       std::size_t next) {
  const std::size_t n = std::min(newest.size(), used.size());
  for (std::size_t k = 0; k < n; ++k) {
    const std::size_t i = (next + k) % n;
    if (newest[i] > used[i] + 1e-6)
      return i;
  }
  return std::nullopt;
}

} // namespace detection
