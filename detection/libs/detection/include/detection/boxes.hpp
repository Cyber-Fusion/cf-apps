// From the network's boxes to the evidence the tracker reads (a `Frame`):
// near-identical boxes suppressed, each kept box turned into bearings by the
// camera's model, the frame's own usable bearings, the best 32. CPU only; the
// network itself is `network/detector.hpp`.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "detection/evidence.hpp"
#include "detection/geometry.hpp"

namespace detection {

/// One box of the network, in the pixels of the picture it saw.
struct Detection {
  /// COCO's class; 0 is a person.
  int label = 0;
  float score = 0.0f;
  float x0 = 0, y0 = 0, x1 = 0, y1 = 0;
};

/// A camera of the robot's set: a pinhole over the UPRIGHT frame its node
/// publishes (optical x right, y down, z forward), mounted in Base. The mount
/// is given as yaw, pitch and roll from "looking straight ahead, upright": R =
/// Rz(yaw) Ry(-pitch) Rx(roll) R0, R0 the optical frame (optical x = -Base y, y
/// = -Base z, z = +Base x); positive yaw turns left, positive pitch looks up.
/// The values are a calibration (the app's detection.yaml).
struct CameraModel {
  std::uint32_t id = 0;
  /// The upright frame it is calibrated for, px.
  int width = 0, height = 0;
  /// Focal length (fx = fy) and principal point, px.
  double f = 0.0, cx = 0.0, cy = 0.0;
  /// The optical frame in Base.
  Pose base_from_optical;

  static CameraModel from_angles(std::uint32_t id, int width, int height,
                                 double f, double cx, double cy, double yaw,
                                 double pitch, double roll, const Vec3 &centre);
  /// The same camera for a picture `scale` times its calibrated size (0.5: a
  /// half-size decode).
  CameraModel scaled(double scale) const;
  /// A pixel's line of sight in Base, unit length.
  Vec3 ray(double u, double v) const;
  /// The bearing of a pixel from the optical centre in Base's xy plane, rad,
  /// counterclockwise.
  double bearing(double u, double v) const;
};

/// Drops a box overlapping a better one by more than `iou` (intersection over
/// union; `boxes` best first): near-identical boxes only, so a child in front
/// of an adult keeps both.
void suppress(std::vector<Detection> &boxes, double iou);

/// The evidence of one processed frame: `boxes` (persons, best first,
/// suppressed already; in the pixels of a picture `scale` times smaller than
/// the calibrated one, a decode at 1/scale) as boxes of the calibrated frame
/// and bearings from the camera's centre, the best `Frame::kMaxBoxes`, and the
/// bearings the frame could see a person at.
Frame frame_of(const CameraModel &camera, double stamp,
               std::span<const Detection> boxes, double scale = 1.0);

} // namespace detection
