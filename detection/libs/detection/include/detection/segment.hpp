// A LiDAR cloud into the objects a person could be: the returns deskewed by the
// robot's motion over the scan and placed in Base by the static mount, the
// floor fitted, the occupied 0.1 m columns above it binned on a fixed grid, and
// the objects (columns reaching the torso band, connected) with their shape. No
// allocation per cloud once the buffers have grown to the largest cloud seen.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "detection/geometry.hpp"
#include "detection/params.hpp"

namespace detection {

/// One LiDAR return in lidar_link, and when it was taken, s after the cloud's
/// stamp.
struct Point {
  float x, y, z, t;
};

/// One occupied column: its returns and their lowest and highest height above
/// the floor, cm.
struct Cell {
  std::uint16_t n = 0; // 0: empty
  std::uint8_t hmin = 255;
  std::uint8_t hmax = 0;
};

/// The floor in Base: z = a x + b y + c.
struct Floor {
  double a = 0.0, b = 0.0, c = 0.0;
  double z(double x, double y) const { return a * x + b * y + c; }
};

/// An object above the floor: connected columns reaching the torso band.
struct Blob {
  /// Its centre in Base on the floor, m.
  double bx, by;
  /// Its centre in the people frame, on the floor, m.
  Vec3 at;
  /// Its footprint's long and short extents, m; its highest and lowest return
  /// above the floor, m.
  double major, minor, hmax, hmin;
  int cells;
};

/// The grid of one cloud and the objects in it.
class Segmenter {
public:
  static constexpr double kCell = 0.1; // m
  static constexpr int kN = 202;       // columns from -10.1 to 10.1 m
  static constexpr int kOff = 101;
  /// Columns this many apart (Chebyshev) are one object: a person's two legs
  /// are one. An object too large to be a person is joined again adjacent only
  /// (a person beside furniture is joined to it only across a gap).
  static constexpr int kLink = 2;
  /// The torso band's floor, m; within 1 m the LiDAR's view ends lower.
  static constexpr double kBand = 0.95, kBandNear = 0.6;

  explicit Segmenter(const Params &params);

  /// The robot model's mount, once known (the node reads it from /tf_static).
  void mount(const Pose &mount) { params_.mount = mount; }
  /// The valid returns of the cloud loaded.
  std::size_t points() const { return base_.size(); }

  /// Loads a cloud: each return deskewed to the cloud's stamp by `motion` (Base
  /// at stamp + span in Base at stamp, the robot's motion over `span` s;
  /// identity for none) and placed in Base.
  void load(std::span<const Point> cloud, const Pose &motion, double span);
  /// Fits the floor and bins the columns 0.3 to 10 m out, 0.08 to 2.5 m above
  /// it, outside the robot's body; and marks the cells where the floor itself
  /// returned (within 8 cm of it).
  void bin();
  /// The objects of the binned columns, each placed in the people frame by
  /// `base` (Base there).
  const std::vector<Blob> &blobs(const Pose &base);

  const Floor &floor() const { return floor_; }
  /// The column at Base cell (ix, iy), or nullptr when empty or off the grid.
  const Cell *at(int ix, int iy) const {
    const int i = ix + kOff, j = iy + kOff;
    if (i < 0 || j < 0 || i >= kN || j >= kN)
      return nullptr;
    const Cell &c = grid_[static_cast<std::size_t>(i) * kN + j];
    return c.n ? &c : nullptr;
  }
  /// Whether the floor itself returned at Base cell (ix, iy): it was seen.
  bool floor_seen(int ix, int iy) const {
    const int i = ix + kOff, j = iy + kOff;
    return i >= 0 && j >= 0 && i < kN && j < kN &&
           floor_seen_[static_cast<std::size_t>(i) * kN + j];
  }
  static int cell_of(double v) {
    return static_cast<int>(std::floor(v / kCell));
  }

private:
  void fit_floor();

  Params params_;
  std::vector<Vec3> base_; // the cloud in Base
  std::vector<Vec3> near_; // the floor fit's candidates
  std::vector<double> zs_;
  Floor floor_;
  std::vector<Cell> grid_;
  std::vector<std::int32_t>
      label_; // per cell: -1 to label, -2 none, else its object
  std::vector<std::int32_t> used_; // the cells occupied this cloud
  std::vector<std::uint8_t> floor_seen_;
  std::vector<std::int32_t> floor_used_; // the cells the floor returned in
  std::vector<std::int32_t> stack_, members_, parts_;
  /// Labels the unlabelled columns connected to `seed` within `link` cells as
  /// `id`, into `members_`.
  void collect(std::int32_t seed, int link, std::int32_t id);
  /// The object of `members_`, placed by `base`.
  Blob shape(const Pose &base) const;
  std::vector<Blob> blobs_;
};

} // namespace detection
