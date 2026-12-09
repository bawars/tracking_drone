#!/usr/bin/env bash
# start the dev container on any Linux machine, from any folder
set -e
repo="$(cd "$(dirname "$0")/.." && pwd)"

args=(-it --rm --name tracking
      -v "$repo/ros2_ws:/ros2_ws" -w /ros2_ws
      -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1
      -v /tmp/.X11-unix:/tmp/.X11-unix:rw)

# GPU access differs per machine
if [ -e /dev/dri ]; then
    args+=(--device /dev/dri)
    for group in video render; do
        gid="$(getent group "$group" | cut -d: -f3)"
        if [ -n "$gid" ]; then args+=(--group-add "$gid"); fi
    done
fi
if command -v nvidia-smi >/dev/null; then
    args+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
fi

exec docker run "${args[@]}" tracking
