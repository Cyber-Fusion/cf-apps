// What the node hands the pipeline, decoded and checked here so the ROS node
// only moves messages: a PointCloud2's returns with their times, GLIM's
// /ayg_slam/status, the camera whose frame is next. No ROS types: the cloud
// comes as its layout and bytes.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "detection/pose_source.hpp"
#include "detection/segment.hpp"

namespace detection {

/// A PointCloud2's layout: the offsets of the fields read (-1 when absent) and
/// the strides.
struct CloudLayout {
  std::uint32_t width = 0, height = 0, point_step = 0, row_step = 0;
  bool big_endian = false;
  /// float32 x, y, z; float64 timestamp (s, absolute), optional.
  int x = -1, y = -1, z = -1, timestamp = -1;
};

/// The returns of a cloud stamped `stamp`, their times after it, into `out`
/// (which keeps its capacity). An error says why the cloud is refused (a field
/// missing or outside a point, rows beyond the data, big-endian); empty when it
/// is read.
std::string decode_cloud(const CloudLayout &layout,
                         std::span<const std::uint8_t> data, double stamp,
                         std::vector<Point> &out);

/// One /ayg_slam/status (version 1), read strictly as ayg_slam writes it
/// (chain.hpp's status_of): its session, its state and its pose with the pose's
/// own stamp.
struct SlamStatus {
  std::uint32_t session = 0;
  SlamState state = SlamState::Ended;
  double pose_stamp = 0.0;
  Pose pose;
};

/// The status in `text`; nothing for anything else (not JSON, another version,
/// a session of 0 or above 32 bits, an unknown state, a pose not finite or not
/// a unit quaternion).
std::optional<SlamStatus> parse_slam_status(const std::string &text);

/// The cameras taken in turn: the first from `next` on whose newest frame is
/// newer than the last one inferred on. `newest` and `used` are each camera's
/// stamps (0: none yet).
std::optional<std::size_t> next_camera(std::span<const double> newest,
                                       std::span<const double> used,
                                       std::size_t next);

} // namespace detection
