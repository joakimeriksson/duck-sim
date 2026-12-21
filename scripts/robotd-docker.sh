#!/bin/sh
# robotd in a Linux container on this Mac, on duck-sim's bus over TCP.
#
#   uv run duck-sim --no-pty --tcp 0.0.0.0:7810      # first, in another terminal
#   sh scripts/robotd-docker.sh                       # builds the image once, then robotd
#   sh scripts/robotd-docker.sh enable | walk | ctl health    # in the same container, by name
#
# The cargo registry and the build live in named volumes, so only the first run compiles the world.
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
NAME=duck-sim-robotd
case "${1:-up}" in
up)
    docker build -t "$NAME" -f "$ROOT/docker/robotd.Dockerfile" "$ROOT/docker"
    TTY=-i; [ -t 0 ] && TTY=-it
    exec docker run --rm $TTY --name "$NAME" \
        --add-host=host.docker.internal:host-gateway \
        -v "$ROOT:/duck" -v duck-sim-cargo:/usr/local/cargo/registry -v duck-sim-target:/target \
        -e CARGO_TARGET_DIR=/target -e DUCK_BUS="${DUCK_BUS:-host.docker.internal:7810}" \
        "$NAME" sh /duck/scripts/robotd-linux.sh ;;
*)
    TTY=-i; [ -t 0 ] && TTY=-it
    exec docker exec $TTY -e CARGO_TARGET_DIR=/target "$NAME" sh /duck/scripts/robotd-linux.sh "$@" ;;
esac
