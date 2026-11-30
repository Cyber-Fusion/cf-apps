# tilt_watch

Says whether the robot's body is `level`, `tilted` or `over`, in its log and on a topic of its
own, `/tilt_watch/state` (latched). It only reads the robot, so it runs in any phase.

It is the small app: a thin C++ node over a Rust library, the shape every app here takes.
Copy it to start your own.

In a shell on the robot's graph (on an Ayg: `source /etc/ayg/user/ros.bash`):

```sh
make run
```

## How it is built

```text
libs/tilt/               the library: Rust, no ROS, tested with cargo test
  src/lib.rs             the rule
  src/capi.rs            its C API, the one door the node uses
src/tilt_watch/          the ROS 2 package: C++, it moves messages
  src/tilt_watch.cpp
  CMakeLists.txt         builds the library with cargo, writes its header, links both
```

The node reads `/imu/throttled` and hands each orientation to the library. The library holds
the rule: the angle between the body's up axis and the world's, two thresholds, a margin on
the way back so a body at a threshold does not flicker, and a time a new state must hold
before it counts. A message that carries no orientation is not judged.

## Parameters

The thresholds are parameters of the node, read once when it starts:

```sh
make run ARGS="--ros-args -p tilted_rad:=0.25 -p hold_s:=0.5"
```

## Tests

The rule is tested without the node and without a robot:

```sh
cd libs/tilt && cargo test
```

`make test` runs the same tests through the package.
