#!/usr/bin/env bash
# docker/run.sh -- the build container (docker/Dockerfile), with this
# checkout mounted at its own path and every file written as you.
#
#   docker/run.sh --session    a shell in this checkout's SHARED container:
#                              every terminal that runs it joins the same
#                              one (one /tmp, so the channel driver and the
#                              consoles of the two-station demo meet), and
#                              it stops when its last shell exits.
#                              ./bootstrap.sh opens one.
#   docker/run.sh COMMAND...   a command in a container of its own, from the
#                              current directory (when inside the checkout):
#                              docker/run.sh make -C cport
#   docker/run.sh              a shell in a container of its own
#
#   --report     the image with LaTeX and mermaid-cli
#   --hw         ALL of the host's /dev and its network: the JTAG probe's
#                tty, a bridge or voice server on the host, flashing.
#                Without it a Linux host still passes its USB devices
#                (/dev/bus/usb), so the consoles reach the boards. Docker
#                Desktop's VM (macOS, Windows) passes no USB through.
#   --build      rebuild the image first (otherwise it is built when missing)
#   --setup CMD  (--session) run CMD in the container when the session
#                STARTS, before its first shell; joining one skips it
#
# Inside, `python` is the image's venv (/opt/venv). The host's ./venv is
# not used: it was built against the host's Python.
set -euo pipefail

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(dirname "$HERE")
IMAGE=${OFDM_IMAGE:-ofdm-transceiver-build}
TARGET=dev BUILD=false HW=false SESSION=false SETUP=

die() { printf 'run.sh: %s\n' "$*" >&2; exit 1; }

while [ $# -gt 0 ]; do
    case $1 in
        --report)  TARGET=report ;;
        --hw)      HW=true ;;
        --build)   BUILD=true ;;
        --session) SESSION=true ;;
        --setup)   [ $# -ge 2 ] || die "--setup needs a command"
                   SETUP=$2; shift ;;
        --)        shift; break ;;
        -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'
                   exit 0 ;;
        -*)        die "unknown option $1 (--help)" ;;
        *)         break ;;
    esac
    shift
done

command -v docker >/dev/null 2>&1 \
    || die "docker is not installed (https://docs.docker.com/engine/install/)"
docker info >/dev/null 2>&1 \
    || die "cannot reach the Docker daemon: is it running, and may you use it?"

TAG=$IMAGE:$TARGET
if $BUILD || ! docker image inspect "$TAG" >/dev/null 2>&1; then
    docker build --target "$TARGET" -t "$TAG" -f "$HERE/Dockerfile" "$ROOT"
fi

# the current directory if it is inside the checkout, else its root
case $PWD/ in
    "$ROOT"/*) WD=$PWD ;;
    *)         WD=$ROOT ;;
esac

# every container: the checkout, your uid and groups (plugdev/dialout:
# the boards and the probe under --hw), your time zone
run_args=(-v "$ROOT:$ROOT" --user "$(id -u):$(id -g)" -e HOME=/tmp)
for g in $(id -G); do
    run_args+=(--group-add "$g")
done
if [ -e /etc/localtime ]; then
    run_args+=(-v /etc/localtime:/etc/localtime:ro)
fi
if $HW; then
    # all of /dev rather than named devices: a board re-enumerates (new
    # device node) on every reset and flash
    run_args+=(--privileged -v /dev:/dev --network host)
elif [ -d /dev/bus/usb ]; then
    # USB only, by default: libusb lists the boards from /sys either way,
    # but opening one needs its node. The directory is bind-mounted, not
    # passed with --device, so a board that re-enumerates (a reset, a
    # flash) appears under its new number; major 189 is USB devices. The
    # nodes keep their host permissions (the udev rule's plugdev/uaccess),
    # so this is exactly the access you have outside.
    run_args+=(-v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule='c 189:* rmw')
fi
term=(-e TERM="${TERM:-xterm}")

if ! $SESSION; then
    tty=(-i)
    if [ -t 0 ] && [ -t 1 ]; then
        tty+=(-t)
    fi
    [ $# -gt 0 ] || set -- bash
    exec docker run --rm --init "${tty[@]}" "${run_args[@]}" "${term[@]}" \
        -w "$WD" "$TAG" "$@"
fi

# --- the shared session ------------------------------------------------
# One container per checkout and image (and --hw), kept alive by a sleep;
# each shell is a `docker exec` into it.
[ $# -eq 0 ] || die "--session opens a shell; it takes no command"
[ -t 0 ] && [ -t 1 ] || die "--session opens a shell: run it on a terminal"
NAME=ofdm-transceiver-build-$(printf %s "$ROOT" | cksum | cut -d' ' -f1)-$TARGET
if $HW; then
    NAME=$NAME-hw
fi
exec_it=(docker exec -it "${term[@]}" -w "$WD" "$NAME")

if [ "$(docker inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null)" = true ]
then
    echo "joining the running build container $NAME"
    [ -z "$SETUP" ] || echo "(its setup ran when it started)"
else
    docker rm -f "$NAME" >/dev/null 2>&1 || true      # a stopped leftover
    docker run -d --init --name "$NAME" "${run_args[@]}" -w "$ROOT" \
        "$TAG" sleep infinity >/dev/null
    if [ -n "$SETUP" ]; then
        "${exec_it[@]}" bash -c "$SETUP" || printf '\n%s\n' \
            "(the setup failed, see above; the shell is open to look into it)"
    fi
fi

cat <<EOF

== build container $NAME
   image $TAG; \`python\` is /opt/venv (the docs' ./venv/bin/python)
   another terminal: ./bootstrap.sh (or docker/run.sh --session) joins it
   it stops when its last shell exits

EOF
rc=0
"${exec_it[@]}" bash || rc=$?

# the last shell out stops the container. A shell is a bash on a
# terminal; a joiner racing this check may lose its container, and
# simply runs the command again.
if ! docker exec "$NAME" sh -c \
        'ps -eo tty=,comm= | grep -qE "^pts/[0-9]+ +bash$"' 2>/dev/null; then
    docker rm -f "$NAME" >/dev/null 2>&1 || true
fi
exit "$rc"
