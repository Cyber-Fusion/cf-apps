# detection: make build | test | engine | run | clean. In a shell on the robot's graph
# (on an Ayg: source /etc/ayg/user/ros.bash).
SHELL := /bin/bash
.DEFAULT_GOAL := build
.PHONY: build test engine run clean help ros
# One target after the other, also under `make -j`: `clean build` must not race.
.NOTPARALLEL:

# Arguments for the node, as in: make run ARGS="-p min_score:=0.6"
ARGS ?=

# The network's model (install.sh fetches it; its hash is in models.sha256) and the TensorRT
# engine `make engine` builds from it for this board. Both stay in data/, which git ignores.
ONNX := dfine_n_coco_640_b1.onnx
ENGINE := data/dfine_n_coco_640_b1.fp16.engine
ENGINE_TOOL := install/detection_core/bin/detection_engine
ONNX_SHA = $(shell awk '$$2 == "$(ONNX)" {print $$1}' models.sha256)

ros:
	@[ -n "$$ROS_DISTRO" ] || { echo "ROS 2 is not set up in this shell (on an Ayg: source /etc/ayg/user/ros.bash first)" >&2; exit 1; }

build: ros ## Build the library and the node
	colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

test: build ## The library's tests and the package's
	colcon test
	colcon test-result --verbose

engine: build ## Build this board's TensorRT engine from the model (once; about ten minutes)
	@[ -x $(ENGINE_TOOL) ] || { echo "the build found no CUDA or TensorRT: run ./install.sh, then make clean build" >&2; exit 1; }
	@[ -r data/$(ONNX) ] || { echo "data/$(ONNX) is missing: run ./install.sh" >&2; exit 1; }
	@cd data && sha256sum --check --quiet --ignore-missing ../models.sha256
	@if [ -s $(ENGINE) ] && $(ENGINE_TOOL) check $(ONNX_SHA) $(ENGINE) >/dev/null 2>&1; then \
		echo "the engine is this board's already: nothing to build"; \
	else \
		$(ENGINE_TOOL) build data/$(ONNX) $(ONNX_SHA) $(ENGINE); \
	fi

run: build ## Start the app in this terminal; Ctrl-C stops it
	source install/setup.bash && ros2 run detection detection_node --ros-args \
		--params-file src/detection/config/detection.yaml \
		-p models:=$(CURDIR)/models.sha256 -p engine:=$(CURDIR)/$(ENGINE) $(ARGS)

clean: ## Remove what the build wrote (the model and the engine in data/ stay)
	rm -rf build install log

help: ## Show this help
	@grep -E '^[a-z]+:.*## ' $(MAKEFILE_LIST) | awk 'BEGIN {FS = ":.*## "}; {printf "  %-6s %s\n", $$1, $$2}'
