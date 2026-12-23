# Setup from scratch

Versions below were read from the working machine on 2026-12-23 (docker images, installed packages, running container).
`setup.sh` does all of it; the sections explain what it does and how to do it by hand.

## Short version

    git clone https://github.com/RonSK03/iith-drone-sim.git && cd iith-drone-sim
    ./setup/setup.sh          # exit code 3 = driver installed: reboot, run it again
    ./setup/run.sh test       # must end with TEST OK
    ./setup/run.sh stream     # livestream, only your IP can connect

`setup.sh` accepts NVIDIA's Isaac Sim license for you (`ACCEPT_EULA=Y` in `run.sh`). It needs sudo and can be run again safely.

## Machine it was tested on

| | |
|---|---|
| OS | Ubuntu 22.04.5, kernel 5.15, x86_64 |
| GPU | NVIDIA L4, 24 GB (an RTX-capable GPU is required) |
| Driver | 580.196.07 (`setup.sh` warns below 580) |
| CPU / RAM / disk | 28 cores, 121 GB, 97 GB disk with 56 GB used after setup; needs 50 GB free to start |
| Docker | docker-ce 29.9.2, nvidia-container-toolkit 1.20.1 |

The driver was already on the VM, so the script's driver install step has not been tested.

## What gets installed

1. **Docker** from get.docker.com, **nvidia-container-toolkit** from NVIDIA's apt repo, then
   `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker`.
2. **Pegasus Simulator** 5.1.0, commit `e13dc659686b09fffb05275988b70e5dc66983da`, cloned to `~/drone_ws/PegasusSimulator`, unmodified.
3. **Isaac Sim** image `nvcr.io/nvidia/isaac-sim:5.1.0` (22.9 GB, no NGC login used), digest
   `sha256:f3563cb2ba0c18af0b2fb321360dcb73a917b899f879e3213623d6bee484fa54`.
4. **Our image** `iith-drone-sim:5.1.0` = Isaac Sim + Pegasus as an editable pip install (which pulls pymavlink 2.4.50):

       sudo docker build -t iith-drone-sim:5.1.0 -f setup/Dockerfile ~/drone_ws/PegasusSimulator

5. **Python libraries** in `~/drone_ws/pylibs`, installed with Isaac's own Python 3.11 (`/isaac-sim/python.sh -m pip install --target`):

   | Libraries | Why |
   |---|---|
   | numpy 1.26.0, scipy 1.15.3 | must equal the versions inside Isaac Sim |
   | cvxpy 1.7.5, clarabel 0.11.1, osqp 1.1.3, scs 3.4.0 | MPC and FPP; the solver is CLARABEL (Isaac bundles osqp 0.6.7, which clashes) |
   | networkx 3.6.1 | FPP |
   | drake 1.51.1, Mosek 11.1.2 | IRIS + GCS; installed with `--no-deps`. Drake links to the Mosek library, no Mosek license needed |

No ROS and no PX4 are needed. No conda or host Python packages either (a `~/drake-venv` on the old VM was only a trial).

## Workspace

`WS` (default `~/drone_ws`) holds everything outside the repo; set the same `WS=/path` for `setup.sh` and `run.sh` to move it.

| Host | Container |
|---|---|
| the repo | `/isaac-sim/drone_ws/sim` |
| `$WS/pylibs` | `/isaac-sim/drone_ws/pylibs` |
| `$WS/PegasusSimulator` | `/isaac-sim/drone_ws/PegasusSimulator` |
| `$WS/cache/kit` | `/isaac-sim/kit/cache` |
| `$WS/cache/ov` | `/root/.cache/ov` |
| `$WS/cache/glcache` | `/root/.cache/nvidia/GLCache` |
| `$WS/cache/computecache` | `/root/.nv/ComputeCache` |

The caches only make later starts faster.

## Run command

What `run.sh stream` starts (plus the firewall below):

    WS=~/drone_ws; C=/isaac-sim/drone_ws; PUBLIC_IP=$(curl -fsS https://api.ipify.org)
    sudo docker run -d --name iith-drone-sim --gpus all --network host \
      -e ACCEPT_EULA=Y -e OMNI_KIT_ALLOW_ROOT=1 -e PUBLIC_IP="$PUBLIC_IP" -e PYTHONUNBUFFERED=1 \
      -v "$PWD:$C/sim" -v "$WS/pylibs:$C/pylibs" -v "$WS/PegasusSimulator:$C/PegasusSimulator" \
      -v "$WS/cache/kit:/isaac-sim/kit/cache" -v "$WS/cache/ov:/root/.cache/ov" \
      -v "$WS/cache/glcache:/root/.cache/nvidia/GLCache" -v "$WS/cache/computecache:/root/.nv/ComputeCache" \
      -w /tmp --entrypoint /isaac-sim/python.sh iith-drone-sim:5.1.0 -B $C/sim/main.py \
      "--/app/livestream/publicEndpointAddress=$PUBLIC_IP" --/app/livestream/port=49100

| Variable | Meaning |
|---|---|
| `ACCEPT_EULA=Y` | accepts the Isaac Sim license |
| `OMNI_KIT_ALLOW_ROOT=1` | Isaac runs as root in the container |
| `PUBLIC_IP` | the VM's public address, given to the streaming client; `main.py` stops without it. Set it to override the lookup |
| `PYTHONUNBUFFERED=1` | logs appear at once |

## Ports and access

- The stream needs inbound **TCP 49100** and **UDP 47998**. Open both in the cloud provider's firewall, only for your own IP.
- The stream has no password. `run.sh stream` calls `stream_firewall.sh <your ip>`, which blocks the streaming ports for everyone
  else (iptables, lost at reboot, set again at every `run.sh stream`). Your IP is taken from the SSH connection, or give it:
  `./setup/run.sh stream <ip>`.
- Watch with NVIDIA's **Isaac Sim WebRTC Streaming Client**, one viewer at a time:
  https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/download.html

## Pushing from a new machine

    gh auth login --hostname github.com --git-protocol https --web && gh auth setup-git
    git config user.name <login>; git config user.email <id>+<login>@users.noreply.github.com      # both from: gh api user

## Not in git

`results/` (maps, sets, paths, plots) is generated again at the first start. The first start is slower: shaders are compiled.
