#!/usr/bin/env bash
# Install everything the sim needs on a fresh Ubuntu + NVIDIA RTX machine. Safe to run again: finished steps are skipped.
#   ./setup/setup.sh          workspace = ~/drone_ws (override with WS=/path)
# Exit code 3 = NVIDIA driver was just installed: reboot, then run this again.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="${WS:-$HOME/drone_ws}"
ISAAC=nvcr.io/nvidia/isaac-sim:5.1.0
IMAGE=iith-drone-sim:5.1.0
PEGASUS_COMMIT=e13dc659686b09fffb05275988b70e5dc66983da      # 2026-07-24, still version 5.1.0
# numpy / scipy must equal the versions bundled with Isaac Sim 5.1.0
PYLIBS="numpy==1.26.0 scipy==1.15.3 cvxpy==1.7.5 clarabel==0.11.1 networkx==3.6.1 osqp==1.1.3 scs==3.4.0"
DRAKE="drake==1.51.1 Mosek==11.1.2"
say() { echo "[SETUP] $*"; }
die() { echo "[SETUP] ERROR: $*" >&2; exit 1; }
apt_get() { sudo env DEBIAN_FRONTEND=noninteractive apt-get "$@"; }

say "1/6 machine"
[ "$(uname -m)" = x86_64 ] || die "needs x86_64"
sudo -n true 2>/dev/null || sudo -v || die "needs sudo"
MISSING=(); for p in git:git curl:curl gpg:gnupg lspci:pciutils iptables:iptables ss:iproute2; do
  command -v "${p%%:*}" >/dev/null || MISSING+=("${p#*:}"); done
[ ${#MISSING[@]} = 0 ] || { apt_get update -q; apt_get install -yq "${MISSING[@]}"; }

if ! nvidia-smi >/dev/null 2>&1; then
  lspci | grep -qi nvidia || die "no NVIDIA GPU found; Isaac Sim needs an RTX GPU (e.g. L4, A10, RTX)"
  say "NVIDIA driver missing -> installing"
  apt_get update -q; apt_get install -yq ubuntu-drivers-common
  sudo ubuntu-drivers install
  say "driver installed. REBOOT, then run setup.sh again."; exit 3
fi
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader
DRV=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader | head -1)
[ "${DRV%%.*}" -ge 580 ] || say "WARNING: driver $DRV is older than the 580 series this setup was tested with"

say "2/6 docker"
if ! command -v docker >/dev/null; then
  T=$(mktemp); curl -fsSL https://get.docker.com -o "$T"; sudo sh "$T"; rm -f "$T"
fi
sudo docker info >/dev/null 2>&1 || sudo systemctl start docker
if ! command -v nvidia-ctk >/dev/null; then
  curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor --yes -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
  curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
    | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
    | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list >/dev/null
  apt_get update -q; apt_get install -yq nvidia-container-toolkit
  sudo nvidia-ctk runtime configure --runtime=docker; sudo systemctl restart docker
fi

say "3/6 Pegasus Simulator -> $WS/PegasusSimulator"
mkdir -p "$WS"
[ -d "$WS/PegasusSimulator/.git" ] || git clone -q https://github.com/PegasusSimulator/PegasusSimulator.git "$WS/PegasusSimulator"
if [ "$(git -C "$WS/PegasusSimulator" rev-parse HEAD)" != "$PEGASUS_COMMIT" ]; then
  git -C "$WS/PegasusSimulator" fetch -q origin; git -C "$WS/PegasusSimulator" checkout -q "$PEGASUS_COMMIT"
fi

say "4/6 Isaac Sim image (large download the first time)"
if ! sudo docker image inspect "$ISAAC" >/dev/null 2>&1; then
  FREE=$(df -BG --output=avail "$(sudo docker info -f '{{.DockerRootDir}}')" | tail -1 | tr -dc 0-9)
  [ "$FREE" -ge 50 ] || die "only ${FREE} GB free on the docker disk, need 50"
  sudo docker pull -q "$ISAAC"
fi
sudo docker build -q -t "$IMAGE" -f "$REPO/setup/Dockerfile" "$WS/PegasusSimulator"

say "5/6 solver libraries -> $WS/pylibs"
if [ "$(cat "$WS/pylibs/.versions" 2>/dev/null)" != "$PYLIBS" ]; then
  sudo rm -rf "$WS/pylibs.new"; mkdir -p "$WS/pylibs.new"
  # pip prints "dependency conflicts" about Isaac's own packages here; harmless, they are not touched (--target)
  sudo docker run --rm --entrypoint bash -v "$WS/pylibs.new:/pylibs" "$IMAGE" -c \
    "/isaac-sim/python.sh -m pip install -q --no-cache-dir --target /pylibs $PYLIBS && chown -R $(id -u):$(id -g) /pylibs"
  echo "$PYLIBS" > "$WS/pylibs.new/.versions"
  [ ! -e "$WS/pylibs" ] || mv "$WS/pylibs" "$WS/pylibs.old.$(date +%s)"
  mv "$WS/pylibs.new" "$WS/pylibs"
fi

# Drake (IRIS + GCS). --no-deps: it must not bring its own numpy / matplotlib; Mosek = a library it links to (no license needed)
if [ "$(cat "$WS/pylibs/.drake" 2>/dev/null)" != "$DRAKE" ]; then
  sudo docker run --rm --entrypoint bash -v "$WS/pylibs:/pylibs" "$IMAGE" -c \
    "/isaac-sim/python.sh -m pip install -q --no-cache-dir --no-deps --upgrade --target /pylibs $DRAKE && chown -R $(id -u):$(id -g) /pylibs"
  echo "$DRAKE" > "$WS/pylibs/.drake"
fi

say "6/6 check"
sudo docker run --rm --gpus all --entrypoint bash -v "$WS/pylibs:/pylibs" "$IMAGE" -c '
  nvidia-smi -L && PYTHONPATH=/pylibs /isaac-sim/python.sh -c "
import cvxpy as cp
x = cp.Variable(); cp.Problem(cp.Minimize((x - 1)**2)).solve(solver=\"CLARABEL\"); assert abs(x.value - 1) < 1e-4
print(\"cvxpy\", cp.__version__, \"CLARABEL ok\")
from pydrake.geometry.optimization import Iris; from pydrake.planning import GcsTrajectoryOptimization; print(\"drake ok\")"' || die "check failed"
say "DONE. Next: ./setup/run.sh test   then   ./setup/run.sh stream"
