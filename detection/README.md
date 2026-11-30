# detection

The people the robot sees: where each one is, how they move, and which one they stay. It
publishes them on `/detection/people`, where the world viewer, a recording or a program of
yours reads them. It only reads the robot, so it runs in any phase, and it stops nothing: the
robot does not slow or halt for a person because this app runs.

It is the large app: a thin C++ node over a C++ library, because a full LiDAR cloud and two
cameras' pictures pass through it. For a small app to copy, start from
[`tilt_watch`](../tilt_watch).

## Set it up

On the computer that runs the app, once. Its network needs a Jetson with NVIDIA's apt
repository; on an Ayg that is the user board, where the app is in `~/cf-apps/detection`:

```sh
cd ~/cf-apps/detection
./install.sh                       # CUDA's compiler, TensorRT, the model (asks for sudo; 2.4 GB)
source /etc/ayg/user/ros.bash
make build
make engine                        # this board's TensorRT engine, about ten minutes
```

Then, with the robot up:

```sh
source /etc/ayg/user/ros.bash
make run
```

`./install.sh --check` says what is missing and changes nothing. `install.sh` holds the
TensorRT packages at the version it installed, so that an upgrade does not move them away
from the engine built for them. To let them go:
`sudo apt-mark unhold libnvinfer10 libnvinfer-plugin10 libnvonnxparsers10 libnvinfer-headers-dev`.

Without the engine the app still runs: it follows what the LiDAR sees, names nobody, and
says `NO_ENGINE` in its messages.

## How it works

The LiDAR's cloud gives the columns standing on the floor and follows them as they move. A
column is not yet a person: a chair and a pillar are columns too. Cameras 1 and 2 name the
people: a network finds persons in each picture, and a box names the column on its bearing,
once two pictures agree. A named column is a person, with an id that stays theirs while the
cloud follows them, also when they leave the cameras' view for a few seconds.

The app works only while `/detection/people` has a reader. With nobody reading, it takes
nothing from the robot; three seconds after the last reader leaves it lets go of the cloud
and the cameras again.

## What it reads and publishes

| Reads | |
|---|---|
| `/lidar/points_raw_half` | the LiDAR's cloud at half its rate, with a time on every point |
| `/camera1/color/image_raw/compressed`, `/camera2/...` | the pictures of cameras 1 and 2, the newest taken when used; only with an engine |
| `/state_estimator/odom` | the body's motion |
| `/ayg_slam/status` | the SLAM pose and its session |
| `/tf_static` | where the LiDAR sits on the body |

| Publishes | Type | |
|---|---|---|
| `/detection/people` | `ayg_msgs/People` | the people, at every cloud step and every processed picture; a slow heartbeat saying `SUSPENDED` when it has no cloud or no pose |
| `/detection/people/boxes` | `ayg_msgs/PersonBoxes` | every processed picture's boxes |
| `/detection/people/frames` | `sensor_msgs/CompressedImage` | the pictures people were named on, at most two a second a camera, only while read |

"The messages", below, says what a message holds and how to read the stream.

The cloud and the pictures are the expensive part of `reads`: the robot sends them to the
app for as long as the app has a reader. Stop reading `/detection/people` and it sends
them no more.

## The messages

`/detection/people` carries `ayg_msgs/msg/People`, reliable. On an Ayg, `ayg docs messages`
has every field.

| Field | What it holds |
|---|---|
| `header.frame_id` | The frame of every position: SLAM's `glim_odom`, or the estimator's `odom` |
| `header.stamp` | The cloud the positions are placed at; the time of sending in a suspended message |
| `schema_version` | 2 |
| `session`, `pose_session` | The detector's session, and the SLAM session the positions belong to (0 for `odom`). A restart, a change of the pose's source or a new SLAM session starts a new detector session |
| `base` | The robot's pose in that frame at that stamp. Meaningless while `FAULT_NO_POSE` is set |
| `health`, `faults` | `HEALTH_READY`, `HEALTH_DEGRADED` or `HEALTH_SUSPENDED`, and why it is not ready: `FAULT_NO_ENGINE`, `FAULT_NO_CAMERA`, `FAULT_NO_POSE`, `FAULT_NO_CLOUD` |
| `people` | The persons, the 32 nearest to the robot when there are more |

Each person:

| Field | What it holds |
|---|---|
| `id` | The person's number within a session; not kept across sessions |
| `position` | Where the person is on the floor, in the message's frame, in metres |
| `velocity`, `velocity_valid` | The person's velocity over the floor, in m/s. Use it only when `velocity_valid` is true |
| `sight` | None or one camera box of this person: the camera's id, the frame's stamp, the picture's size and the box in its upright pixels |
| `kind` | `KIND_NAMED`: a camera named this person. `KIND_UNSEEN`: the LiDAR follows them and no camera names them now |
| `posture` | `POSTURE_UNKNOWN` today. `POSTURE_STANDING` and `POSTURE_SEATED` are there for a detector that tells them apart |

How to read the stream:

- Each message is the whole list at its stamp. A person who is not in it is not shown now;
  one the app still follows comes back under the same `id`.
- An app that has had no usable cloud or pose for 0.5 s sends a message twice a second with
  `HEALTH_SUSPENDED`, its faults and no people.

`/detection/people/boxes` (`ayg_msgs/msg/PersonBoxes`) carries, for each camera frame the app
processed, its boxes (none, or up to 32), each with a score from 0 to 1, in pixels, with
bearings in radians in `Base`.

## Calibration and parameters

`src/detection/config/detection.yaml` holds the parameters and the two cameras'
calibration: each camera's picture size, focal length, centre and mounting on the body. The
values in it were measured on one robot and are a starting point on another: a box names
the column on its bearing, so a camera mounted a few degrees off names the wrong one. Measure
your own and put them there. A calibration holds for the picture size written beside it:
run the cameras at that size.

One parameter for a run:

```sh
make run ARGS="-p min_score:=0.6"
```

## How it is built

```text
libs/detection/          the library: C++, no ROS, tested with synthetic clouds and pictures
  include/detection/   the pipeline: segment, tracker, evidence, persons
  include/detection/network/   the network on the GPU and its engine
src/detection/       the ROS 2 package: C++, it moves messages
  src/detection_node.cpp
  config/detection.yaml
models.sha256            the model's hash; the engine is keyed to it
install.sh               what the board needs, and the model
tools/export_dfine.py    how the model was exported (not needed to run the app)
```

[`libs/detection/README.md`](libs/detection/README.md) walks through the library.

The node holds no rule. It decodes nothing and judges nothing: a message comes in, the
library is called, a message goes out. That is why the tracker can be tested on a laptop
with no robot, and why the same library would serve another program.

## Tests

```sh
make test
```

The library's tests build their own clouds, tracks and pictures. The package's test starts
the node on a ROS domain of its own, away from the robot's graph. The network's own test
needs the engine: `DETECTION_ENGINE=$PWD/data/dfine_n_coco_640_b1.fp16.engine make test`.

## The model

D-FINE-N trained on COCO, Apache License 2.0: see [NOTICE](NOTICE). `install.sh` fetches it
and checks it against `models.sha256`. The TensorRT engine `make engine` builds from it
is built on the board that uses it: it is keyed to the model, TensorRT's version and the
GPU, and the app refuses an engine with another key instead of failing on it.
