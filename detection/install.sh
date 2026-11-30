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

# TensorRT's runtime and its headers must be one version. The runtime's decides when one is
# installed (this board's own, or an earlier run's), else the newest of major version 10 that
# this board's repository offers; every TensorRT package is asked for at exactly that version
# (unasked, apt takes newer headers than the runtime). The -dev packages are left out: they
# carry 3.5 GB of static libraries the app never links, and the one thing needed from them,
# the ONNX parser's header, is taken out of its package below.
TRT_PACKAGES="libnvinfer10 libnvinfer-plugin10 libnvonnxparsers10 libnvinfer-headers-dev"
OTHER_PACKAGES="cuda-nvcc-$CUDA cuda-cudart-dev-$CUDA nlohmann-json3-dev libjpeg-dev libgtest-dev"

# Installed, held or not (a held package's status reads `hold ok installed`).
installed() { [ "$(dpkg-query -W -f='${db:Status-Status}' "$1" 2>/dev/null)" = installed ]; }
version_of() { dpkg-query -W -f='${Version}' "$1" 2>/dev/null; }
candidate() { apt-cache policy libnvinfer10 2>/dev/null | awk '/Candidate:/ {print $2}'; }

want=""
if installed libnvinfer10; then want="$(version_of libnvinfer10)"; fi

need=""
for p in $TRT_PACKAGES; do
  if ! installed "$p" || [ "$(version_of "$p")" != "$want" ]; then need="$need $p"; fi
done
for p in $OTHER_PACKAGES; do
  installed "$p" || need="$need $p"
done

if [ -z "$need" ]; then
  say "the packages are installed (TensorRT $want)"
elif [ "$CHECK" = 1 ]; then
  say "not installed, or not at the runtime's version:$need"
  missing=1
else
  # The lists first: a candidate read from stale lists is a version apt can no longer fetch.
  # shellcheck disable=SC2086
  $SUDO apt-get update
  [ -n "$want" ] || want="$(candidate)"
  case "$want" in
    10.*) ;;
    *)
      say "this board's apt offers no TensorRT 10 (libnvinfer10 reads '${want:-nothing}'): is it a Jetson with NVIDIA's repository?" >&2
      exit 1
      ;;
  esac
  pinned=""
  for p in $TRT_PACKAGES; do pinned="$pinned $p=$want"; done
  say "installing TensorRT $want, CUDA ${CUDA/-/.}'s compiler and the build dependencies"
  # A TensorRT package this script held at another version is moved to the runtime's.
  # shellcheck disable=SC2086
  $SUDO apt-get install --no-install-recommends --allow-downgrades --allow-change-held-packages -y $pinned $OTHER_PACKAGES
fi

# Held, so a later upgrade cannot move the headers away from the runtime, or the runtime away
# from the engine built for it (`sudo apt-mark unhold <packages>` lets them go again).
held="$(apt-mark showhold 2>/dev/null || true)"
unheld=""
for p in $TRT_PACKAGES; do
  if installed "$p" && ! grep -qx "$p" <<<"$held"; then unheld="$unheld $p"; fi
done
if [ -n "$unheld" ]; then
  if [ "$CHECK" = 1 ]; then
    say "installed but not held:$unheld"
    missing=1
  else
    # shellcheck disable=SC2086
    $SUDO apt-mark hold $unheld >/dev/null
    say "held at $want:$unheld"
  fi
fi

# ======================== The ONNX parser's header ========================== #

HEADERS=data/tensorrt/include
# The header's version is the installed runtime's, noted beside it.
header_ok() { [ -r "$HEADERS/NvOnnxParser.h" ] && [ "$(cat "$HEADERS/version" 2>/dev/null)" = "$(version_of libnvinfer10)" ]; }

# Always the copy in data/, also on a board that has the -dev package: the build looks there
# first, so the header it compiles against is the one whose version was checked here.
if header_ok; then
  say "the ONNX parser's header is in data/ at the runtime's version"
elif [ "$CHECK" = 1 ]; then
  say "the ONNX parser's header is not in data/ (or not at the runtime's version)"
  missing=1
else
  v="$(version_of libnvinfer10)"
  as_owner rm -rf "$HEADERS"
  as_owner mkdir -p "$HEADERS"
  if installed libnvonnxparsers-dev && [ "$(version_of libnvonnxparsers-dev)" = "$v" ]; then
    # This board has the package at the runtime's version: its own files, no download.
    say "copying the ONNX parser's header from this board's libnvonnxparsers-dev $v"
    for h in $(dpkg -L libnvonnxparsers-dev | grep '/NvOnnx[^/]*\.h$' || true); do
      as_owner cp "$h" "$HEADERS/"
    done
  else
    tmp="$(as_owner mktemp -d)"
    say "taking the ONNX parser's header out of libnvonnxparsers-dev $v"
    (cd "$tmp" && as_owner apt-get download "libnvonnxparsers-dev=$v" >/dev/null)
    as_owner dpkg-deb --extract "$tmp"/libnvonnxparsers-dev_*.deb "$tmp/x"
    # Wherever the package keeps them (usr/include/<machine>/ on a Jetson).
    as_owner find "$tmp/x" -name 'NvOnnx*.h' -exec cp {} "$HEADERS/" \;
    as_owner rm -rf "$tmp"
  fi
  printf '%s\n' "$v" | as_owner tee "$HEADERS/version" >/dev/null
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
  as_owner mkdir -p data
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
