# CyberFusion Apps

Programs for an Ayg robot, one folder each. Run one, read how it is built, copy it to start
your own.

| App | What it does | Moves the body |
|---|---|---|
| [`tilt_watch`](tilt_watch) | Says when the body is level, tilted or over. The small one: start from it | no |
| [`detection`](detection) | The people the robot sees: where each one is, and which one they stay | no |

## What an app is

An app is a program that runs on the robot's user board and talks to the robot over its ROS 2
graph. Every app is one folder with the same parts:

```text
<app>/
  app.toml       what it reads from the robot, what it publishes, whether it moves the body
  README.md      what it does and how to use it
  Makefile       make build | test | run | clean
  libs/<name>/   the logic: a library that knows nothing of ROS, tested without a robot
  src/<pkg>/     the ROS 2 package: a thin C++ node that only moves messages
  install.sh     only where the board lacks something the app needs
```

What holds for every app:

- **It runs on the user board.** The main board runs the robot, and an app never runs there.
- **The logic is a library, the node is thin.** The rule, the state machine or the tracker
  lives in `libs/`, with its tests and no ROS. It is written in Rust; where the data is heavy
  (a full cloud, a picture) it is C++. The node in `src/` subscribes, publishes and calls the
  library.
- **It publishes message types the robot already has**: the robot's own (`ayg_msgs`) and the
  standard ones. Then the bridge, a recording and a viewer read what the app publishes like
  any other topic of the robot.
- **`app.toml` says what it costs and what it can do.** `reads` lists the robot's topics the
  app takes. The main board sends them to the user board for as long as the app reads them,
  so a full cloud or a camera's pictures are the expensive ones. `moves_the_body` says
  whether the app can command the body.
- **Nothing starts by itself.** `make run` starts an app in your terminal and Ctrl-C stops it.
- **Its names are its own.** Packages named `ayg_*` are the robot's; an app takes another
  name, so it never stands in for a part of the robot.

## Run an app

On the user board, in a shell on the robot's graph:

```sh
source /etc/ayg/user/ros.bash
cd ~/cf-apps/tilt_watch
make run
```

`make run` builds what is not built yet. `make test` runs the library's tests and the
package's. `make clean` removes what the build wrote. If `~/cf-apps` is not on the board:

```sh
git clone https://github.com/Cyber-Fusion/cf-apps ~/cf-apps
```

An app's own `README.md` says what it needs beyond that: `detection` has an `install.sh` to
run once.

## Write your own

1. Copy `tilt_watch` to a folder with your app's name.
2. Put your rule in `libs/<name>` with its tests, and what the node needs of it in the
   library's C API.
3. Make the node in `src/<pkg>` move your messages and call the library.
4. Fill in `app.toml`, and write in `README.md` what the app does.

`ayg docs programs` on the robot explains the pattern and the seam between the two languages.
An app that others could use is welcome here as a pull request.

## License

MIT, see [LICENSE](LICENSE).
