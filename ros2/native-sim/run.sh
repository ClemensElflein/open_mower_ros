#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "$0")"
if [[ ! -r install/setup.bash || ! -x install/openmower_bringup/bin/mosquitto ]]; then
    echo "The simulator build is missing or incomplete. Run 'pixi run --locked build' in $PWD first." >&2
    exit 1
fi
source install/setup.bash

if [[ $1 != state && -z $DISPLAY && -z $WAYLAND_DISPLAY ]]; then
    echo "Gazebo needs a graphical display. Run this command from a desktop terminal." >&2
    exit 1
fi

case "$1" in
    demo|lawn-test)
        ## Only the lawn test overrides the recorded dock as the starting pose.
        start_args=()
        if [[ $1 == lawn-test ]]; then
            start_args+=(--use-fixture-start)
        fi
        exec python ../src/openmower_simulation/test/real_map_mission.py --backend gazebo --gui \
            --map ../test/maps/starter-garden/map.json --artifacts "$PWD/artifacts/$1" "${start_args[@]}"
        ;;
    sim)
        exec ros2 launch openmower_bringup mower.launch.py plant_backend:=gazebo gazebo_gui:=true \
            start_sim_broker:=true data_dir:="$PWD/sim-data"
        ;;
    state)
        exec ros2 topic echo --once --qos-durability transient_local /mission/state
        ;;
    *)
        echo "Choose demo, lawn-test, sim or state." >&2
        exit 2
        ;;
esac
