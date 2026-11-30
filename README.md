# CyberFusion Apps

Programs for CyberFusion robots, one folder each. Run one, read how it is built, copy it to
start your own.

| App | What it does | Moves the body |
|---|---|---|
| [`tilt_watch`](tilt_watch) | Says when the body is level, tilted or over. The small one: start from it | no |
| [`detection`](detection) | The people the robot sees: where each one is, and which one they stay | no |

## What an app is

An app is a program that talks to a robot over its ROS 2 graph. It is no part of the robot's
own software: it runs beside it, wherever the robot's graph reaches. Every app is one folder
with the same parts:

```text
<app>/
  app.toml       what it reads from the robot, what it publishes, whether it moves the body
  README.md      what it does and how to use it
  Makefile       make build | test | run | clean
  libs/<name>/   the logic: a library that knows nothing of ROS, tested without a robot
  src/<pkg>/     the ROS 2 package: a thin C++ node that only moves messages
  install.sh     only where the computer lacks something the app needs
```

What holds for every app:

- **It runs beside the robot's own software, not inside it.** The computer that holds the
  robot on its legs carries nothing else, and an app never runs there. On an Ayg that
  computer is the main board, and an app runs on the user board.
- **The logic is a library, the node is thin.** The rule, the state machine or the tracker
  lives in `libs/`, with its tests and no ROS. It is written in Rust; where the data is heavy
  (a full cloud, a picture) it is C++. The node in `src/` subscribes, publishes and calls the
  library.
- **It publishes message types the robot already has**: the robot's own and the standard
  ones. Then the bridge, a recording and a viewer read what the app publishes like any other
  topic of the robot.
- **`app.toml` says what it costs and what it can do.** `reads` lists the robot's topics the
  app takes. The robot sends them to the app for as long as it reads them, so a full cloud
  or a camera's pictures are the expensive ones. `moves_the_body` says whether the app can
  command the body.
- **Nothing starts by itself.** `make run` starts an app in your terminal and Ctrl-C stops it.
- **Its names are its own.** The names the robot's own software uses are the robot's (on an
  Ayg, packages named `ayg_*`); an app takes another, so it never stands in for a part of
  the robot.

## Run an app

In a shell on the robot's graph, in the app's folder:

```sh
make run
```

`make run` builds what is not built yet. `make test` runs the library's tests and the
package's. `make clean` removes what the build wrote. An app's own `README.md` says what it
needs beyond that: `detection` has an `install.sh` to run once.

### On an Ayg

Ayg is the robot these apps run on today. An app runs on its user board, the computer inside
the robot that is yours, and never on its main board. The apps are there in `~/cf-apps`, and
`/etc/ayg/user/ros.bash` puts a shell on the robot's graph:

```sh
source /etc/ayg/user/ros.bash
cd ~/cf-apps/tilt_watch
make run
```

If `~/cf-apps` is not there:

```sh
git clone https://github.com/Cyber-Fusion/cf-apps ~/cf-apps
```

## Write your own

1. Copy `tilt_watch` to a folder with your app's name.
2. Put your rule in `libs/<name>` with its tests, and what the node needs of it in the
   library's C API.
3. Make the node in `src/<pkg>` move your messages and call the library.
4. Fill in `app.toml`, and write in `README.md` what the app does.

On an Ayg, `ayg docs apps` explains the pattern and the seam between the two languages. An
app that others could use is welcome here as a pull request.

## License

MIT, see [LICENSE](LICENSE).
