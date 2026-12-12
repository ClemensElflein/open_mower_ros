#!/usr/bin/env bash
# Build the editable packages with the ROS dependencies from setup.sh.
set -eo pipefail
cd -- "$(dirname -- "$0")/.."

if [[ ! -r devenv/install/local_setup.bash ]]; then
    echo "Run ./dev setup before building the workspace." >&2
    exit 1
fi
source devenv/install/local_setup.bash

## Keep debug symbols and let ROS select pinned libraries at run time.
cmake_args=("-DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE:-RelWithDebInfo}" -DBUILD_TESTING=ON
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_POLICY_VERSION_MINIMUM=3.10
    -DCMAKE_EXE_LINKER_FLAGS=-Wl,--enable-new-dtags
    -DCMAKE_SHARED_LINKER_FLAGS=-Wl,--enable-new-dtags
    -DCMAKE_MODULE_LINKER_FLAGS=-Wl,--enable-new-dtags)

colcon build --base-paths src --parallel-workers 2 --symlink-install "$@" \
    --cmake-args "${cmake_args[@]}"

# A package selection requests only ROS packages. The V1 bridge is a separate CMake project.
if [[ $# == 0 ]]; then
    cmake -S ../native -B build/native "${cmake_args[@]}" \
        -DCMAKE_INSTALL_PREFIX="$PWD/install/openmower_bringup"
    cmake --build build/native
    cmake --install build/native
fi
