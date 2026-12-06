# Build environment for this repository: the Python model, the C port
# and its suites, the demo console, the STM32 radio firmware (ARM GCC,
# QEMU, OpenOCD). Target "report" adds LaTeX and mermaid-cli for
# technical-report/.
#
#   ./bootstrap.sh [--firmware] [--report] [--hw]   a shell in it (builds
#                                                   it on first use)
#   docker/run.sh [--report] [--hw] [COMMAND...]    a command in it
#
# Ubuntu 24.04 because the repository is developed and validated on it:
# the same compilers (gcc 13.3, arm-none-eabi 13.2.1) and QEMU, so the
# radio image built here is byte-identical to the one on the boards.
#
# The image holds TOOLS only. The checkout is mounted at run time
# (docker/run.sh) and its Python packages live in /opt/venv: OFDM_VENV,
# which cport/Makefile and bootstrap.sh read, points there, so a host
# ./venv is neither used nor touched. Inside, `python` IS that venv --
# write `python experiments/...` where the docs say `./venv/bin/python`.
#
# The package lists live in ../bootstrap.sh, so the image and a native
# setup cannot drift apart; only bootstrap.sh, requirements.txt and
# constraints.txt are in the build context (../.dockerignore).

FROM ubuntu:24.04 AS dev
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8
COPY bootstrap.sh requirements.txt constraints.txt /opt/ofdm-bootstrap/
RUN /opt/ofdm-bootstrap/bootstrap.sh --native --steps system --firmware --yes \
 && rm -rf /var/lib/apt/lists/*
ENV OFDM_VENV=/opt/venv \
    PATH=/opt/venv/bin:$PATH \
    MPLBACKEND=Agg
RUN /opt/ofdm-bootstrap/bootstrap.sh --native --steps venv \
 && rm -rf /root/.cache \
 && chmod -R a+rX /opt/venv
# docker/run.sh runs as YOUR uid. Ubuntu's image has a user `ubuntu` at
# 1000 and nothing else, so another uid has no passwd entry and the
# default prompt would read "I have no name!"; this one names neither.
# It also adds your host groups, which have no names in here, and
# bash.bashrc's sudo hint runs `groups`, which complains about each one
# ("cannot find name for group ID 984"): a .hushlogin in $HOME (/tmp, set
# by run.sh) skips that hint. The safe.directory entry is for runs as a
# uid that does not own the checkout (root), where git refuses it.
RUN git config --system --add safe.directory '*' \
 && echo 'PS1="(ofdm-build) \w\$ "' >> /etc/bash.bashrc \
 && touch /tmp/.hushlogin
CMD ["bash"]

# --- technical report: LaTeX + mermaid-cli -------------------------------
# mermaid renders through a headless Chrome that puppeteer downloads at
# install time; PUPPETEER_CACHE_DIR keeps it where any uid can run it.
# The pinned mermaid-cli is the one the committed diagrams were made with.
FROM dev AS report
ENV PUPPETEER_CACHE_DIR=/opt/puppeteer
RUN /opt/ofdm-bootstrap/bootstrap.sh --native --steps system --report --yes \
 && apt-get update \
 && apt-get install -y --no-install-recommends nodejs npm \
        fonts-dejavu-core fonts-liberation \
        libnss3 libatk1.0-0t64 libatk-bridge2.0-0t64 libcups2t64 libdrm2 \
        libxkbcommon0 libxcomposite1 libxdamage1 libxfixes3 libxrandr2 \
        libgbm1 libpango-1.0-0 libcairo2 libasound2t64 \
 && npm install -g --no-fund --no-audit @mermaid-js/mermaid-cli@11.12.0 \
 && chmod -R a+rX /opt/puppeteer \
 && rm -rf /var/lib/apt/lists/* /root/.npm
