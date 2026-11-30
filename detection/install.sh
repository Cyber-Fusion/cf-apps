#!/usr/bin/env bash
# detection: what the user board needs before `make build` finds the network.
#
#   ./install.sh           install the packages and fetch the model
#   ./install.sh --check   say what is missing; change nothing
#
# It installs, with apt (it asks for sudo; about 2.4 GB to download, 3.3 GB on the disk, nearly
# all of it TensorRT's runtime): the CUDA compiler and runtime headers, TensorRT's runtime,
# headers and ONNX parser, and three small build dependencies. It puts the ONNX parser's header
# and the network's model into data/ and checks the model against models.sha256. It starts
# nothing and builds nothing: `make build`, `make engine` and `make run` are yours to run.
#
# Run it as yourself. SUDO names the command that gains root, for a caller without a
# terminal (SUDO="sudo -A" SUDO_ASKPASS=/path/to/helper ./install.sh). Run as root (a
# board's setup does), it installs directly and fetches the model as the folder's owner.
#
# On a machine without a GPU (a laptop) the app builds without the network once
# nlohmann-json3-dev, libjpeg-dev and libgtest-dev are installed: the tracker follows what the
# LiDAR sees and names nobody, and /detection/people says NO_ENGINE.
set -euo pipefail
cd "$(dirname "$0")"

CHECK=0
[ "${1:-}" = "--check" ] && CHECK=1

SUDO="${SUDO:-sudo}"
OWNER="$(stat -c %U .)"
if [ "$(id -u)" = 0 ]; then
  SUDO=""
fi
# What lands in data/ belongs to the folder's owner, also when root runs this.
as_owner() {
  if [ "$(id -u)" = 0 ] && [ "$OWNER" != root ]; then
    runuser -u "$OWNER" -- "$@"
  else
    "$@"
  fi
}
CUDA="13-2"
MODEL="dfine_n_coco_640_b1.onnx"
MODEL_URL="${DETECTION_MODEL_URL:-https://github.com/Cyber-Fusion/cf-apps/releases/download/detection-model-1/$MODEL}"

say() { printf '%s\n' "$*"; }
missing=0

# ============================== The packages ================================ #

# TensorRT's runtime and its headers must be one version: the newest runtime of major
# version 10 this board's repository offers decides, and every TensorRT package is asked
# for at exactly that version (unasked, apt takes newer headers than the runtime). The -dev
# packages are left out: they carry 3.5 GB of static libraries the app never links, and the
# one thing needed from them, the ONNX parser's header, is taken out of its package below.
trt_version() { apt-cache policy libnvinfer10 2>/dev/null | awk '/Candidate:/ {print $2}'; }

TRT_PACKAGES="libnvinfer10 libnvinfer-plugin10 libnvonnxparsers10 libnvinfer-headers-dev"
OTHER_PACKAGES="cuda-nvcc-$CUDA cuda-cudart-dev-$CUDA nlohmann-json3-dev libjpeg-dev libgtest-dev"

installed() { dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q 'install ok installed'; }

need=""
for p in $TRT_PACKAGES $OTHER_PACKAGES; do
  installed "$p" || need="$need $p"
done

if [ -n "$need" ]; then
  if [ "$CHECK" = 1 ]; then
    say "not installed:$need"
    missing=1
  else
    v="$(trt_version)"
    case "$v" in
      10.*) ;;
      *)
        say "this board's apt offers no TensorRT 10 (libnvinfer10 reads '${v:-nothing}'): is it a Jetson with NVIDIA's repository?" >&2
        exit 1
        ;;
    esac
    pinned=""
    for p in $TRT_PACKAGES; do pinned="$pinned $p=$v"; done
    say "installing TensorRT $v, CUDA ${CUDA/-/.}'s compiler and the build dependencies"
    # shellcheck disable=SC2086
    $SUDO apt-get update
    # shellcheck disable=SC2086
    $SUDO apt-get install --no-install-recommends -y $pinned $OTHER_PACKAGES
    # Held, so a later upgrade cannot move the headers away from the runtime.
    # shellcheck disable=SC2086
    $SUDO apt-mark hold $TRT_PACKAGES >/dev/null
  fi
else
  say "the packages are installed"
fi

# ======================== The ONNX parser's header ========================== #

as_owner mkdir -p data
HEADERS=data/tensorrt/include
installed_trt() { dpkg-query -W -f='${Version}' libnvinfer10 2>/dev/null; }
# The header's version is the installed runtime's, noted beside it.
header_ok() { [ -r "$HEADERS/NvOnnxParser.h" ] && [ "$(cat "$HEADERS/version" 2>/dev/null)" = "$(installed_trt)" ]; }

if [ -r /usr/include/aarch64-linux-gnu/NvOnnxParser.h ] || [ -r /usr/include/NvOnnxParser.h ]; then
  say "the ONNX parser's header is installed on this board"
elif header_ok; then
  say "the ONNX parser's header is in data/ at the runtime's version"
elif [ "$CHECK" = 1 ]; then
  say "the ONNX parser's header is not in data/ (or not at the runtime's version)"
  missing=1
else
  v="$(installed_trt)"
  tmp="$(as_owner mktemp -d)"
  say "taking the ONNX parser's header out of libnvonnxparsers-dev $v"
  (cd "$tmp" && as_owner apt-get download "libnvonnxparsers-dev=$v" >/dev/null)
  as_owner dpkg-deb --extract "$tmp"/libnvonnxparsers-dev_*.deb "$tmp/x"
  as_owner mkdir -p "$HEADERS"
  as_owner cp "$tmp"/x/usr/include/*/NvOnnx*.h "$HEADERS/"
  printf '%s\n' "$v" | as_owner tee "$HEADERS/version" >/dev/null
  as_owner rm -rf "$tmp"
  header_ok || { say "the ONNX parser's header could not be taken from its package" >&2; exit 1; }
fi

# ================================ The model ================================= #

model_ok() { [ -r "data/$MODEL" ] && (cd data && sha256sum --check --status --ignore-missing ../models.sha256); }

if model_ok; then
  say "the model is in data/ and matches models.sha256"
elif [ "$CHECK" = 1 ]; then
  say "the model is not in data/ (or does not match models.sha256)"
  missing=1
else
  say "fetching the model"
  as_owner curl --fail --location --silent --show-error --output "data/$MODEL.part" "$MODEL_URL"
  as_owner mv "data/$MODEL.part" "data/$MODEL"
  if ! model_ok; then
    rm -f "data/$MODEL"
    say "the fetched model does not match models.sha256: removed" >&2
    exit 1
  fi
  say "the model is in data/ and matches models.sha256"
fi

if [ "$CHECK" = 1 ]; then
  exit "$missing"
fi
say "next: make build, then make engine (once, about ten minutes), then make run"
