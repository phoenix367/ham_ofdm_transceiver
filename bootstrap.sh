#!/usr/bin/env bash
# bootstrap.sh -- the build environment for this repository.
#
#   ./bootstrap.sh            a shell in the BUILD CONTAINER (docker/): the
#                             image is built when it is missing, the
#                             checkout is built in it, then the shell.
#                             Everything the repository builds runs in
#                             there, whatever the host OS. Run it again in
#                             another terminal for a second shell in the
#                             SAME container (the two-station demo needs
#                             three); it stops when its last shell exits.
#   ./bootstrap.sh --native   set up THIS machine instead (Ubuntu/Debian)
#
# Both ways:
#   --firmware   + the STM32 side: the firmware's git submodules (~150 MB)
#                and the radio image; natively also the ARM toolchain,
#                QEMU and OpenOCD, which the image always has
#   --report     + the technical report PDF: the image with LaTeX and
#                mermaid-cli; natively LaTeX, mermaid-cli from npm
#   --check      + the checks (natively they run anyway)
#   --steps LIST exactly these steps, e.g. --steps build,check
# The container only:
#   --hw         all of the host's /dev and its network: the JTAG probe,
#                flashing, a bridge on the host. The boards' USB is
#                passed without it (Linux hosts)
#   --rebuild    rebuild the image first (after changing docker/ or the
#                package lists below)
#   --no-shell   build (and check) without the shell -- also what happens
#                when not run on a terminal
# Natively only:
#   --yes        install the missing apt packages without asking
#   --unpinned   pip installs the newest versions, not constraints.txt's
#
# Steps, in this order (the container runs deps,build by default;
# natively all five run):
#   system  the missing apt packages (natively)
#   venv    ./venv at the versions pinned in constraints.txt (natively;
#           the image has its own in /opt/venv)
#   deps    the firmware's git submodules (--firmware)
#   build   the golden vectors (when the model changed) and the demo
#           console; the radio image (--firmware), the report (--report)
#   check   every C suite and the 44 bit-exact article checks; one C suite
#           on Cortex-M7 under QEMU (--firmware)
# Each step only does what is missing, so re-running is cheap.
#
# The voice pipeline (voice/) has its own Python 3.10 venv and PyTorch:
# voice/setup.sh. SoapySDR for the SDR tools is a system binding, see
# requirements.txt.
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# OFDM_VENV: the build container keeps its venv in /opt/venv; cport/Makefile
# reads the same variable.
VENV=${OFDM_VENV:-$ROOT/venv}
export OFDM_VENV=$VENV

PKG_CORE="build-essential pkg-config git ca-certificates python3 python3-venv
          libncurses-dev libusb-1.0-0-dev zlib1g-dev libportaudio2"
# arm-none-eabi from Ubuntu, not a vendor toolchain: cport/Makefile wants
# the packaged one (a Cortex-A vendor build has no v7e-m multilib), and it
# is what the boards' images were built with. iproute2/procps: `make
# bridge` / `bridge-stop`.
PKG_FIRMWARE="gcc-arm-none-eabi libnewlib-arm-none-eabi binutils-arm-none-eabi
              qemu-system-arm openocd iproute2 procps"
PKG_REPORT="texlive-latex-base texlive-latex-recommended texlive-latex-extra
            texlive-fonts-recommended lmodern"
MERMAID_CLI="@mermaid-js/mermaid-cli@11.12.0"

FIRMWARE=false REPORT=false NATIVE=false YES=false UNPINNED=false
CHECK=false HW=false REBUILD=false NO_SHELL=false STEPS=

usage() { sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'; }
say()  { printf '\n== %s\n' "$*"; }
note() { printf '   %s\n' "$*"; }
die()  { printf 'bootstrap: %s\n' "$*" >&2; exit 1; }

while [ $# -gt 0 ]; do
    case $1 in
        --firmware) FIRMWARE=true ;;
        --report)   REPORT=true ;;
        --native)   NATIVE=true ;;
        --check)    CHECK=true ;;
        --hw)       HW=true ;;
        --rebuild)  REBUILD=true ;;
        --no-shell) NO_SHELL=true ;;
        --yes|-y)   YES=true ;;
        --unpinned) UNPINNED=true ;;
        --steps)    [ $# -ge 2 ] || die "--steps needs a list"
                    STEPS=$2; shift ;;
        --steps=*)  STEPS=${1#--steps=} ;;
        -h|--help)  usage; exit 0 ;;
        *)          usage >&2; die "unknown option: $1" ;;
    esac
    shift
done
for s in ${STEPS//,/ }; do
    case $s in system|venv|deps|build|check) ;;
        *) die "unknown step '$s' (system, venv, deps, build, check)" ;;
    esac
done
if [ -z "$STEPS" ]; then
    if $NATIVE; then
        STEPS=system,venv,deps,build,check
    elif $CHECK; then
        STEPS=deps,build,check
    else
        STEPS=deps,build
    fi
fi
want() { case ",$STEPS," in *",$1,"*) return 0 ;; esac; return 1; }

# The container: the image already holds the system packages and the
# venv, so only the steps that work on the checkout run in it -- as this
# script again, --native, since in there the container IS the machine.
if ! $NATIVE; then
    inner_steps=()
    for s in ${STEPS//,/ }; do
        case $s in deps|build|check) inner_steps+=("$s") ;; esac
    done
    inner=("$ROOT/bootstrap.sh" --native)
    if [ ${#inner_steps[@]} -gt 0 ]; then
        inner+=(--steps "$(IFS=,; echo "${inner_steps[*]}")")
    fi
    $FIRMWARE && inner+=(--firmware)
    $REPORT && inner+=(--report)
    run=("$ROOT/docker/run.sh")
    $REPORT && run+=(--report)
    $HW && run+=(--hw)
    $REBUILD && run+=(--build)
    if ! $NO_SHELL && [ -t 0 ] && [ -t 1 ]; then
        if [ ${#inner_steps[@]} -gt 0 ]; then
            run+=(--setup "$(printf '%q ' "${inner[@]}")")
        fi
        exec "${run[@]}" --session
    fi
    [ ${#inner_steps[@]} -gt 0 ] || die "nothing to do in the container"
    exec "${run[@]}" -- "${inner[@]}"
fi

have_pkg() {
    # python3-venv is a meta-package; what venv needs is the versioned
    # python3.X-venv under it, often installed without the meta-package
    if [ "$1" = python3-venv ] && python3 -c 'import ensurepip, venv' \
            >/dev/null 2>&1; then
        return 0
    fi
    dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q "install ok installed"
}

step_system() {
    local pkgs=($PKG_CORE) missing=() p
    $FIRMWARE && pkgs+=($PKG_FIRMWARE)
    $REPORT && pkgs+=($PKG_REPORT)
    if ! command -v dpkg-query >/dev/null 2>&1; then
        say "system packages: not a Debian/Ubuntu system"
        note "install the equivalents of: ${pkgs[*]}"
        note "(or use the build container: ./bootstrap.sh without --native)"
        return
    fi
    for p in "${pkgs[@]}"; do
        have_pkg "$p" || missing+=("$p")
    done
    if [ ${#missing[@]} -eq 0 ]; then
        say "system packages: all ${#pkgs[@]} present"
        return
    fi
    say "system packages missing: ${missing[*]}"
    local sudo=()
    [ "$(id -u)" -eq 0 ] || sudo=(sudo)
    if ! $YES; then
        [ -t 0 ] || die "rerun with --yes, or install them yourself"
        local a
        read -r -p "   install them with ${sudo:+sudo }apt-get? [y/N] " a
        [[ $a == [yY]* ]] || die "not installed; the later steps need them"
    fi
    ${sudo[@]+"${sudo[@]}"} apt-get update
    ${sudo[@]+"${sudo[@]}"} env DEBIAN_FRONTEND=noninteractive \
        apt-get install -y --no-install-recommends "${missing[@]}"
}

step_venv() {
    if [ ! -x "$VENV/bin/python" ]; then
        say "Python venv: creating $VENV"
        python3 -m venv "$VENV"
    else
        say "Python venv: $VENV"
    fi
    if [ ! -w "$VENV" ]; then
        # the build container's /opt/venv, provisioned with the image
        note "read-only here; used as provisioned"
        return
    fi
    local req=(-r "$ROOT/requirements.txt")
    $UNPINNED || req+=(-c "$ROOT/constraints.txt")
    "$VENV/bin/pip" install -q --disable-pip-version-check "${req[@]}" || {
        $UNPINNED || note "a pinned version may not exist for $("$VENV/bin/python" -V);" \
                          "--unpinned installs the newest ones"
        die "pip install failed"
    }
    note "$("$VENV/bin/python" -c 'import numpy, scipy, matplotlib
print("numpy", numpy.__version__, " scipy", scipy.__version__,
      " matplotlib", matplotlib.__version__)')"
}

step_deps() {
    $FIRMWARE || return 0
    say "firmware third-party trees (git submodules)"
    make -C "$ROOT/cport" --no-print-directory deps
}

# run a make quietly into a log; on failure show its tail and stop
quiet_make() {
    local log
    log=$(mktemp)
    if ! make --no-print-directory "$@" >"$log" 2>&1; then
        tail -25 "$log" | sed 's/^/   | /'
        rm -f "$log"
        die "make $* failed"
    fi
    QUIET_LOG=$(cat "$log")
    rm -f "$log"
}

# "N passed, M failed" lines of the test suites, summed
tally() {
    awk '/^[0-9]+ passed, [0-9]+ failed/ {p += $1; f += $3; n++}
         END {printf "%d suites: %d checks passed, %d failed\n", n, p, f}'
}

# Build outputs belong to the system that built them. The checkout is
# shared between the host and the container, and a program linked on
# one may not load on the other (another OS, a newer libc), while make
# sees it up to date. A directory whose program cannot load is rebuilt.
own_outputs() {
    local dir=$ROOT/$1 bin=$ROOT/$1/$2
    [ -e "$bin" ] && command -v ldd >/dev/null 2>&1 || return 0
    if ! ldd "$bin" >/dev/null 2>&1 || ldd "$bin" 2>&1 | grep -q "not found"; then
        note "$1 was built on another system: rebuilding it here"
        make -C "$dir/.." --no-print-directory -s clean
    fi
}

step_build() {
    own_outputs cport/build test_link
    own_outputs demoapp/build ofdm_console
    say "golden vectors (regenerated when gen_vectors.py changed)"
    quiet_make -C "$ROOT/cport" src/rom_tables.h
    say "demo console"
    quiet_make -C "$ROOT/demoapp"
    note "$ROOT/demoapp/build/ofdm_console"
    if $FIRMWARE; then
        say "radio firmware"
        quiet_make -C "$ROOT/cport" radiofw
        note "$(grep -A1 -E '^ +text' <<<"$QUIET_LOG" | tail -1 | awk \
            '{printf "cport/build/usb_radio.elf: %d B of flash", $1 + $2}')"
    fi
    if $REPORT; then
        say "technical report"
        command -v mmdc >/dev/null 2>&1 || {
            note "mermaid-cli is missing; diagrams newer than their PNGs"
            note "need it:  npm install -g $MERMAID_CLI"
        }
        quiet_make -C "$ROOT/technical-report"
        note "$(grep -o 'Output written on .*' <<<"$QUIET_LOG" | tail -1)"
        note "technical-report/build/OFDM_Transceiver_Technical_Report.pdf"
    fi
}

step_check() {
    own_outputs cport/build test_link
    say "C port: every C suite"
    quiet_make -C "$ROOT/cport"
    note "$(tally <<<"$QUIET_LOG")"
    say "Python model: the article's worked examples"
    "$VENV/bin/python" "$ROOT/experiments/verify_article.py" | tail -1
    if $FIRMWARE; then
        say "a C suite on Cortex-M7 under QEMU"
        quiet_make -C "$ROOT/cport" qemu SUITE=test_bits
        note "test_bits: $(tally <<<"$QUIET_LOG")"
    fi
}

cd "$ROOT"
for s in system venv deps build check; do
    want "$s" && "step_$s"
done
say "done"
