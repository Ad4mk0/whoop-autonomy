#!/bin/bash
# Starts Betaflight and Gazebo inside the container. Extra arguments go to world.py.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
export GZ_PARTITION=${GZ_PARTITION:-whoop}   # the default needs a user name
run=${RUN_DIR:-/tmp/whoop}
mkdir -p "$run" && cd "$run"
python3 "$here/world.py" "$@" > world.sdf
{ cat "$here/betaflight.txt" "$here/drone.txt"; echo save; } > settings.txt
"$BETAFLIGHT" --config settings.txt > config.log 2>&1
if grep -aE '###|Invalid|ERROR' config.log; then
  echo "Betaflight rejected a setting" >&2; exit 1
fi
trap 'kill $(jobs -p) 2>/dev/null' EXIT
stdbuf -oL "$BETAFLIGHT" > betaflight.log 2>&1 &
sleep 1
gz sim -s -r --headless-rendering world.sdf > gazebo.log 2>&1 &
case " $* " in *" --no-camera "*) ;; *) python3 "$here/bridge.py" > bridge.log 2>&1 & ;; esac
wait -n
echo "simulator stopped, see $run" >&2
exit 1
