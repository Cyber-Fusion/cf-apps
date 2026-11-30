# tilt_watch: make build | test | run | clean. In a shell on the robot's graph
# (on an Ayg: source /etc/ayg/user/ros.bash).
SHELL := /bin/bash
.DEFAULT_GOAL := build
.PHONY: build test run clean help ros
# One target after the other, also under `make -j`: `clean build` must not race.
.NOTPARALLEL:

# Arguments for the node, as in: make run ARGS="--ros-args -p tilted_rad:=0.25"
ARGS ?=

ros:
	@[ -n "$$ROS_DISTRO" ] || { echo "ROS 2 is not set up in this shell (on an Ayg: source /etc/ayg/user/ros.bash first)" >&2; exit 1; }

build: ros ## Build the library and the node
	colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

test: build ## The library's tests and the package's
	colcon test
	colcon test-result --verbose

run: build ## Start the app in this terminal; Ctrl-C stops it
	source install/setup.bash && ros2 run tilt_watch tilt_watch $(ARGS)

clean: ## Remove what the build wrote
	rm -rf build install log

help: ## Show this help
	@grep -E '^[a-z]+:.*## ' $(MAKEFILE_LIST) | awk 'BEGIN {FS = ":.*## "}; {printf "  %-6s %s\n", $$1, $$2}'
