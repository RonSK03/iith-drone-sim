#!/usr/bin/env bash
# Run main.py (settings: sim_config.py) in the Isaac Sim container, in the background.
#   ./setup/run.sh test          one headless lap (view only if run_drone is False), no ports open, then stop; exit 0 = ok
#   ./setup/run.sh stream [ip]   run + WebRTC livestream, reachable only from <ip> (default: the SSH client's IP)
#   ./setup/run.sh status        running? last tracking lines, viewer connected?
#   ./setup/run.sh logs | stop | shell
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; REPO="$(dirname "$HERE")"
WS="${WS:-$HOME/drone_ws}"
IMAGE=iith-drone-sim:5.1.0
NAME=iith-drone-sim; TEST=iith-drone-sim-test
C=/isaac-sim/drone_ws

launch() {   # name, public ip, extra docker args...
  local name=$1 ip=$2; shift 2
  sudo docker image inspect $IMAGE >/dev/null 2>&1 && [ -d "$WS/pylibs" ] || { echo "not installed: run $HERE/setup.sh" >&2; exit 1; }
  mkdir -p "$WS"/cache/{kit,ov,glcache,computecache}
  sudo docker rm -f "$name" >/dev/null 2>&1 || true
  # ACCEPT_EULA=Y accepts the NVIDIA Isaac Sim license
  sudo docker run -d --name "$name" --gpus all "$@" \
    -e ACCEPT_EULA=Y -e OMNI_KIT_ALLOW_ROOT=1 -e PUBLIC_IP="$ip" -e PYTHONUNBUFFERED=1 \
    -v "$REPO:$C/sim" -v "$WS/pylibs:$C/pylibs" -v "$WS/PegasusSimulator:$C/PegasusSimulator" \
    -v "$WS/cache/kit:/isaac-sim/kit/cache" -v "$WS/cache/ov:/root/.cache/ov" \
    -v "$WS/cache/glcache:/root/.cache/nvidia/GLCache" -v "$WS/cache/computecache:/root/.nv/ComputeCache" \
    -w /tmp --entrypoint /isaac-sim/python.sh $IMAGE -B $C/sim/main.py \
    "--/app/livestream/publicEndpointAddress=$ip" --/app/livestream/port=49100 >/dev/null
}

wait_for() {   # name, regex, seconds -> 0 found, 1 crashed / timeout
  local end=$((SECONDS + $3)) out
  while [ $SECONDS -lt $end ]; do
    out=$(sudo docker logs "$1" 2>&1 || true)
    if grep -qE 'Traceback|^\[RUN\] sim_config' <<<"$out"; then grep -A25 -E 'Traceback|^\[RUN\] sim_config' <<<"$out"; return 1; fi
    if grep -qE "$2" <<<"$out"; then return 0; fi
    [ "$(sudo docker inspect -f '{{.State.Running}}' "$1")" = true ] || { echo "container exited"; tail -20 <<<"$out"; return 1; }
    sleep 1
  done
  echo "timeout after $3 s"; tail -5 <<<"$out"; return 1
}

case "${1:-}" in
  test)
    trap 'sudo docker rm -f $TEST >/dev/null 2>&1 || true' EXIT
    # own results folder: a running stream reads results/path_*.npz on every respawn and crashes if it is rewritten
    res=$(mktemp -d)
    launch $TEST 127.0.0.1 -v "$res:$C/sim/results"
    echo "starting (first start compiles shaders, takes longer) ..."
    wait_for $TEST '^\[TRK\] respawn|^\[RUN\] view only' "${TIMEOUT:-540}" || { echo "TEST FAILED"; exit 1; }
    if sudo docker logs $TEST 2>&1 | grep -E '^\[TRK\]' | cut -c1-180; then echo "TEST OK"
    else echo "TEST OK (view only: sim_config.RUN run_drone is False, no lap flown)"; fi ;;
  stream)
    ip="${2:-${SSH_CONNECTION:-}}"; ip="${ip%% *}"
    [ -n "$ip" ] || { echo "no SSH client IP found: ./setup/run.sh stream <ip of the computer you watch from>" >&2; exit 1; }
    "$HERE/stream_firewall.sh" "$ip"          # before the start; set -e: no firewall -> no stream
    pub="${PUBLIC_IP:-$(curl -fsS https://api.ipify.org)}"
    launch $NAME "$pub" --network host
    wait_for $NAME '^\[TRK\] t = +[1-9]|^\[RUN\] view only' "${TIMEOUT:-540}" || { echo "STREAM FAILED"; exit 1; }
    echo "STREAMING. Isaac Sim WebRTC Streaming Client -> server $pub (only $ip can connect)"
    echo "Cloud firewall must allow inbound TCP 49100 and UDP 47998." ;;
  status)
    sudo docker ps -a --filter name=$NAME --format '{{.Names}}: {{.Status}}'
    sudo docker logs --tail 200 $NAME 2>&1 | grep -E '^\[(TRK|ELL)\]|Traceback' | tail -4 | cut -c1-180 || true
    v=$(sudo ss -Htn state established '( sport = :49100 )' | awk '{print $4}' | grep -v '127\.0\.0\.1' || true)
    echo "viewer: ${v:-none connected}" ;;
  logs) exec sudo docker logs --tail 50 -f $NAME ;;
  stop) sudo docker rm -f $NAME >/dev/null 2>&1 && echo stopped || echo "not running" ;;
  shell) exec sudo docker exec -it $NAME bash ;;
  *) sed -n '2,7p' "${BASH_SOURCE[0]}"; exit 2 ;;
esac
