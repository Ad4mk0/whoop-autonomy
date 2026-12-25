# The whole environment: Gazebo Harmonic, Betaflight SITL, the whoop plugin,
# and the Python packages fly_sim.py and the tests need.
# BASE may be any Ubuntu 22.04 image; Gazebo is installed only if it is missing.
ARG BASE=ubuntu:22.04
FROM ${BASE}
USER root
ENV DEBIAN_FRONTEND=noninteractive
RUN set -e; if ! dpkg -s gz-harmonic >/dev/null 2>&1; then \
      apt-get update; apt-get install -y --no-install-recommends ca-certificates curl gnupg; \
      curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/gazebo.gpg; \
      echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/gazebo.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
        > /etc/apt/sources.list.d/gazebo.list; \
      apt-get update; apt-get install -y --no-install-recommends gz-harmonic; fi; \
    for p in build-essential cmake git python3-opencv python3-numpy python3-serial python3-gz-transport13 python3-gz-msgs10 libgl1-mesa-dri libegl1; do \
      dpkg -s $p >/dev/null 2>&1 || missing="$missing $p"; done; \
    if [ -n "$missing" ]; then apt-get update; apt-get install -y --no-install-recommends $missing; fi; \
    rm -rf /var/lib/apt/lists/*

COPY betaflight-lockstep.patch /tmp/
ARG BETAFLIGHT_VERSION=2026.12.2
ARG BETAFLIGHT_COMMIT=f2dcc029b93038e3bb7db1f6add578cea8463cbb
RUN git clone -q --depth 1 -b ${BETAFLIGHT_VERSION} https://github.com/betaflight/betaflight.git /tmp/bf \
 && cd /tmp/bf && test "$(git rev-parse HEAD)" = "${BETAFLIGHT_COMMIT}" \
 && git apply /tmp/betaflight-lockstep.patch \
 && git submodule update -q --init --depth 1 src/config lib/modules/dronecan/libcanard lib/modules/mavlink \
 && make TARGET=SITL -j4 >/tmp/bf.log 2>&1 || { tail -30 /tmp/bf.log; exit 1; } \
 && install -D obj/main/betaflight_SITL.elf /opt/whoop/betaflight && rm -rf /tmp/bf /tmp/bf.log

COPY plugin /src/plugin
RUN cmake -S /src/plugin -B /src/build && cmake --build /src/build \
 && install -D /src/build/libWhoopPlugin.so /opt/whoop/plugins/libWhoopPlugin.so
COPY world.py lens.py bridge.py start.sh betaflight.txt drone.txt /opt/whoop/sim/

ENV BETAFLIGHT=/opt/whoop/betaflight GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/whoop/plugins \
    GZ_IP=127.0.0.1 GZ_PARTITION=whoop HOME=/tmp PYTHONDONTWRITEBYTECODE=1
ENTRYPOINT []
CMD ["/opt/whoop/sim/start.sh"]
