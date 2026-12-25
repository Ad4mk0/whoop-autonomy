#!/bin/bash
# ./sim.sh          start the simulator (Ctrl+C stops it)
# ./sim.sh fly      fly it with the Pocket (second terminal)
# ./sim.sh build    build its container image
# ./sim.sh test     fly the automatic checks
set -eu
cd "$(dirname "$0")"
image=whoop-sim
run() {
  local gpu=(--device /dev/dri)
  for g in render video; do gpu+=(--group-add "$(getent group $g | cut -d: -f3)"); done
  docker run --rm --init --memory 2500m --user "$(id -u):$(id -g)" "${gpu[@]}" "$@"
}
case "${1:-start}" in
  build) docker build ${BASE:+--build-arg BASE="$BASE"} -t $image sim ;;
  start) run --name whoop-sim -p 127.0.0.1:9004:9004/udp -p 127.0.0.1:9010:9010 \
           -p 127.0.0.1:9011:9011/udp $image ;;
  fly)   elrs=$(realpath "${ELRS_GROUNDSTATION:-../elrs-groundstation}")
         [ -f "$elrs/host/link.py" ] || { echo "elrs-groundstation not found at $elrs" >&2; exit 1; }
         auth=${XAUTHORITY:-$HOME/.Xauthority}
         # /dev/input is mounted, not passed with --device, so the Pocket can be replugged
         docker run --rm --init --network host --user "$(id -u):$(id -g)" \
           --group-add "$(getent group input | cut -d: -f3)" \
           -v /dev/input:/dev/input:ro --device-cgroup-rule 'c 13:* r' \
           -e DISPLAY -e XAUTHORITY=/tmp/.xauth -e QT_X11_NO_MITSHM=1 \
           -v "$auth:/tmp/.xauth:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
           -e ELRS_GROUNDSTATION=/elrs -v "$elrs:/elrs:ro" -v "$PWD:/w:ro" -w /w \
           $image python3 fly_sim.py "${@:2}" ;;
  test)  bad=0
         for t in fly_check camera_check reset_check; do
           run --network none -v "$PWD:/w:ro" $image python3 /w/tests/$t.py || bad=1
         done
         exit $bad ;;
  *) sed -n 2,5p "$0"; exit 2 ;;
esac
