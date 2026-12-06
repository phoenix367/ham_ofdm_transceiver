#!/usr/bin/env bash
# docker/run.sh -- run a command in the build container (docker/Dockerfile),
# with this checkout mounted at its own path and every file written as you.
#
#   docker/run.sh                      an interactive shell
#   docker/run.sh make -C cport        a command, run from the current
#                                      directory (when inside the checkout)
#   docker/run.sh --report make -C technical-report
#                                      the image with LaTeX and mermaid-cli
#   docker/run.sh --hw COMMAND         with the host's /dev and network: the
#                                      boards over USB, the JTAG probe's tty,
#                                      a bridge or voice server on the host
#   docker/run.sh --build ...          rebuild the image first (otherwise it
#                                      is built only when missing)
#
# Inside, `python` is the image's venv (/opt/venv). The host's ./venv is
# not used: it was built against the host's Python.
set -euo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(dirname "$HERE")
IMAGE=${OFDM_IMAGE:-ofdm-transceiver-build}
TARGET=dev BUILD=false HW=false

while [ $# -gt 0 ]; do
    case $1 in
        --report) TARGET=report ;;
        --hw)     HW=true ;;
        --build)  BUILD=true ;;
        --)       shift; break ;;
        -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'
                   exit 0 ;;
        -*)       echo "run.sh: unknown option $1 (--help)" >&2; exit 2 ;;
        *)        break ;;
    esac
    shift
done

TAG=$IMAGE:$TARGET
if $BUILD || ! docker image inspect "$TAG" >/dev/null 2>&1; then
    docker build --target "$TARGET" -t "$TAG" -f "$HERE/Dockerfile" "$ROOT"
fi

# the current directory if it is inside the checkout, else its root
case $PWD/ in
    "$ROOT"/*) WD=$PWD ;;
    *)         WD=$ROOT ;;
esac

args=(--rm -i --init
      -v "$ROOT:$ROOT" -w "$WD"
      --user "$(id -u):$(id -g)" -e HOME=/tmp
      -e TERM="${TERM:-xterm}")
# your groups too (plugdev/dialout: the boards and the probe under --hw)
for g in $(id -G); do
    args+=(--group-add "$g")
done
if [ -t 0 ] && [ -t 1 ]; then
    args+=(-t)
fi
# console and log timestamps in your time zone, not UTC
if [ -e /etc/localtime ]; then
    args+=(-v /etc/localtime:/etc/localtime:ro)
fi
if $HW; then
    # all of /dev rather than named devices: a board re-enumerates (new
    # device node) on every reset and flash
    args+=(--privileged -v /dev:/dev --network host)
fi
[ $# -gt 0 ] || set -- bash
exec docker run "${args[@]}" "$TAG" "$@"
