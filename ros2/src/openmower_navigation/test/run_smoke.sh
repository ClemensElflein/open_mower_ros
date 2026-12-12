#!/usr/bin/env bash
set -euo pipefail

## Find the test driver after switching to the private run directory.
script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
## Coverage backend under test.
provider=${1:-slic3r}
if [[ $provider != slic3r && $provider != example && $provider != fields2cover ]]; then
    echo 'Usage: run_smoke.sh [slic3r|example|fields2cover] [ARTIFACT_DIRECTORY]' >&2
    exit 2
fi
## Isolate discovery from other navigation scenarios.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
## Parent directory for retained test evidence.
artifacts=${2:-${TMPDIR:-/tmp}}
mkdir -p "$artifacts"
## Unique workspace for this provider's map and process logs.
run_dir=$(mktemp -d "$artifacts/openmower-navigation-$provider.XXXXXX")
echo "ROS smoke logs are in $run_dir"
cd "$run_dir"
## Leaders of the process groups started by this test.
pids=()
## Interrupt the groups, allow time for ROS shutdown and reap remaining children.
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
setsid ros2 run openmower_coverage "${provider}_provider" >provider.log 2>&1 &
pids+=("$!")
setsid ros2 run openmower_coverage coverage_server --ros-args \
    -p "provider_action:=coverage/providers/$provider" >coverage.log 2>&1 &
pids+=("$!")
## Limit alternative planners to the coverage part of the smoke test.
arguments=()
if [[ $provider != slic3r ]]; then
    arguments+=(--coverage-only)
fi
timeout 110 python3 "$script_dir/smoke_navigation.py" --provider "$provider" "${arguments[@]}"
