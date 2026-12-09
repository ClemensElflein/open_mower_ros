#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
provider=${1:-slic3r}
if [[ $provider != slic3r && $provider != example && $provider != legacy && $provider != fields2cover ]]; then
    echo 'Usage: run_smoke.sh [slic3r|example|legacy|fields2cover] [ARTIFACT_DIRECTORY]' >&2
    exit 2
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
artifacts=${2:-${TMPDIR:-/tmp}}
mkdir -p "$artifacts"
run_dir=$(mktemp -d "$artifacts/openmower-navigation-$provider.XXXXXX")
echo "ROS smoke logs are in $run_dir"
cd "$run_dir"
pids=()
cleanup() {
    local pid running deadline=$((SECONDS + 10))
    for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    while ((SECONDS < deadline)); do
        running=false
        for pid in "${pids[@]}"; do
            if kill -0 -- "-$pid" 2>/dev/null; then running=true; fi
        done
        if [[ $running == false ]]; then break; fi
        sleep 0.1
    done
    for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
    wait || true
}
trap cleanup EXIT

setsid ros2 run openmower_map map_server >map.log 2>&1 &
pids+=("$!")
provider_arguments=()
if [[ $provider == legacy ]]; then
    provider_arguments+=(--ros-args -p planning_timeout_s:=0.3)
fi
setsid ros2 run openmower_coverage "${provider}_provider" "${provider_arguments[@]}" >provider.log 2>&1 &
pids+=("$!")
setsid ros2 run openmower_coverage coverage_server --ros-args \
    -p "provider_action:=coverage/providers/$provider" >coverage.log 2>&1 &
pids+=("$!")
arguments=()
if [[ $provider == slic3r ]]; then
    setsid ros2 launch openmower_navigation navigation.launch.py >nav.log 2>&1 &
    pids+=("$!")
else
    arguments+=(--coverage-only)
fi
timeout 110 python3 "$script_dir/smoke_navigation.py" --provider "$provider" "${arguments[@]}"
