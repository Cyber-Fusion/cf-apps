# detection_core alone, without ROS: who the robot sees. The tracking target (CPU: LiDAR,
# tracker, the cameras' boxes as evidence, the persons), the JPEG decoder, and the network target
# (CUDA, TensorRT) where they are installed. `make` builds; `make help` lists targets. The app's own
# Makefile, two folders up, builds this library and the node together with colcon.

BUILD_DIR ?= build
JOBS ?= $(shell nproc 2>/dev/null || sysctl -n hw.ncpu)

.DEFAULT_GOAL := build
.PHONY: build test clean help

build: ## Configure + build (Release; tests off, so no GTest needed)
	cmake -B $(BUILD_DIR) -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
	cmake --build $(BUILD_DIR) -j$(JOBS)

test: ## Build with tests enabled and run ctest
	cmake -B $(BUILD_DIR) -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
	cmake --build $(BUILD_DIR) -j$(JOBS)
	ctest --test-dir $(BUILD_DIR) --output-on-failure

clean: ## Remove build artifacts
	rm -rf build

help: ## Show this help
	@grep -E '^[a-zA-Z_-]+:.*?## .*$$' $(MAKEFILE_LIST) | \
		awk 'BEGIN {FS = ":.*?## "}; {printf "  \033[36m%-8s\033[0m %s\n", $$1, $$2}'
