#!/bin/bash
# ./sim.sh          start the simulator (Ctrl+C stops it)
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
  start) run --name whoop-sim -p 127.0.0.1:9004:9004/udp -p 127.0.0.1:9010:9010 $image ;;
  test)  for t in fly_check camera_check; do
           run --network none -v "$PWD:/w:ro" $image python3 /w/tests/$t.py
         done ;;
  *) sed -n 2,4p "$0"; exit 2 ;;
esac
