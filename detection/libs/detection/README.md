# The detection library

`detection_core`: who the robot sees, with no ROS. C++, because every cloud and every
picture passes through it. Three targets in one CMake package:

- **`detection_core::tracking`** (CPU only, builds and tests anywhere): from the LiDAR's
  cloud and the cameras' boxes, who is a person, where, and which person they stay.
- **`detection_core::jpeg`** (CPU, libjpeg): a camera frame to RGB at a half, a quarter or
  an eighth of its size, scaled while it is decoded.
- **`detection_core::network`** (CUDA and TensorRT, built only where they are installed):
  the person detector the boxes come from, `include/detection/network/`, namespace
  `detection::network`. `detector.hpp`: D-FINE-N on a TensorRT engine, one inference at a
  time on a lowest-priority stream, preprocessing on the GPU. `engine.hpp`: the engine's
  build from the ONNX and its key (`engine_key.hpp`: the ONNX's sha256, TensorRT's version,
  the GPU and its compute capability; CPU, tested anywhere). `detection_engine` is the
  tool the app's `make engine` runs. The model's provenance: the app's `NOTICE`.

The tracking target, `include/detection/`, namespace `detection`:

- `pose_source.hpp`: Base's pose at a stamp: the SLAM pose with its session (both from one
  `/ayg_slam/status`) carried there by the estimator's relative motion, else the estimator's
  odometry alone (pose session 0).
- `segment.hpp`: a cloud deskewed by the robot's motion over the scan and placed in Base by
  the static mount; the floor fitted in narrowing bands; 0.1 m columns on a fixed 202 x 202
  grid; the objects reaching the torso band with their shape.
- `tracker.hpp`: a constant-velocity Kalman filter in the people frame, a Mahalanobis-gated
  global assignment (`assignment.hpp`), 3-of-5 birth, track-guided support beside furniture,
  twins merged unless a camera boxed them apart, coasting cut short where the LiDAR sees the
  place empty.
- `evidence.hpp`: a processed camera frame's boxes matched one to one with the tracks inside
  their bearings, at the frame's own stamp; named after 2 frames, unnamed after 4 frames
  running that look without a box.
- `persons.hpp`: the identity layer: a person outlives its tracks (held 2.5 s, continued by a
  new track within reach), twins and pairs merged unless boxed apart.
- `boxes.hpp`: the network's boxes into the evidence a frame is: near-identical boxes
  suppressed, the camera's model (a pinhole over the upright frame, mounted in Base) turning
  box edges into bearings.
- `budget.hpp`: the detector's share of the GPU, admitted before each inference.
- `inputs.hpp`: the robot's messages decoded: a cloud's returns with their times, the SLAM
  status.
- `pipeline.hpp`: the pipeline whole, the people session (a new one on a change of pose
  source or SLAM session), the health and faults.

Parameters and their measured values: `params.hpp`. Nothing allocates per cloud once every
buffer has grown to its high-water mark (the largest cloud, the most tracks, boxes and
persons seen).

## Without ROS

The library builds and tests on a laptop, with CMake, a C++20 compiler, nlohmann/json,
libjpeg and GoogleTest:

```sh
make        # the static libraries
make test   # their tests (the network's GPU test skips without DETECTION_ENGINE)
```

The tests build every cloud, track and frame they use: no recording and no robot is needed.
