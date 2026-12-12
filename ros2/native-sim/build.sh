#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "$0")"
## Local root for build products, pinned sources and the ROS overlay.
work_dir=$PWD
## Repository root shared by the ROS packages and the native bridge.
repo_dir=$(cd ../.. && pwd)
## Limit concurrent compiler jobs during the native build.
export CMAKE_BUILD_PARALLEL_LEVEL=2

## Fetch a missing tag and verify the exact commit before using any checkout.
fetch_release() {
    local url=$1 tag=$2 revision=$3 destination=$4
    if [[ ! -e "$destination" ]]; then
        git clone --depth 1 --branch "$tag" "$url" "$destination"
    fi
    if [[ "$(git -C "$destination" rev-parse HEAD)" != "$revision" ]]; then
        printf 'Expected %s at %s. Check the source checkout before retrying.\n' "$revision" "$destination" >&2
        exit 1
    fi
}

git -C "$repo_dir" submodule update --init --recursive
mkdir -p sources
fetch_release https://github.com/uleroboticsgroup/yasmin.git 6.1.4 \
    84581fcfe23b6b5f4a1cf64fd0073ffc5ed8bc7d sources/yasmin
fetch_release https://github.com/ros-navigation/navigation2.git 1.5.3 \
    ae23216fd4d0178f456975b644b842cb482a452e sources/navigation2
# Pin the bridge release that handles resource ownership and shutdown.
fetch_release https://github.com/gazebosim/ros_gz.git 3.0.12 \
    04a45442249b215022fd2a8fdd1c1466d8e623b6 sources/ros_gz
fetch_release https://github.com/eclipse-mosquitto/mosquitto.git v2.1.4 \
    d69b6b757d05857fc54fd3c12628f22cf4b1540d sources/mosquitto
fetch_release https://github.com/DaveGamble/cJSON.git v1.7.19 \
    c859b25da02955fef659d658b8f324b5cde87be3 sources/cjson

# These are the YASMIN packages used by the running mower and its state viewer.
# Let the sourced colcon overlay select its Nav2 libraries before the RoboStack underlay.
## Use a release build with library lookup through the active ROS overlay.
cmake_args=(-DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.10
    -DCMAKE_EXE_LINKER_FLAGS=-Wl,--enable-new-dtags
    -DCMAKE_SHARED_LINKER_FLAGS=-Wl,--enable-new-dtags
    -DCMAKE_MODULE_LINKER_FLAGS=-Wl,--enable-new-dtags)
colcon build --parallel-workers 2 --base-paths \
    "$repo_dir/ros2/src" sources/navigation2 sources/ros_gz/ros_gz_bridge sources/yasmin/yasmin \
    sources/yasmin/yasmin_msgs sources/yasmin/yasmin_ros sources/yasmin/yasmin_viewer \
    --packages-up-to openmower_bringup --cmake-args "${cmake_args[@]}" -DBUILD_TESTING=OFF

cmake -S "$repo_dir/native" -B native-build "${cmake_args[@]}" -DBUILD_TESTING=OFF \
    -DCMAKE_INSTALL_PREFIX="$work_dir/install/openmower_bringup"
cmake --build native-build --parallel 2
cmake --install native-build

# The local broker serves both MQTT and MQTT over WebSockets.
cmake -S sources/cjson -B build/native-cjson "${cmake_args[@]}" \
    -DCMAKE_INSTALL_PREFIX="$work_dir/build/native-cjson/install" -DCMAKE_INSTALL_LIBDIR=lib \
    -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DENABLE_CJSON_TEST=OFF
cmake --build build/native-cjson --parallel 2
cmake --install build/native-cjson
cmake -S sources/mosquitto -B build/native-mosquitto "${cmake_args[@]}" \
    -DcJSON_DIR="$work_dir/build/native-cjson/install/lib/cmake/cJSON" \
    -DCMAKE_INSTALL_PREFIX="$work_dir/install/openmower_bringup" \
    -DCMAKE_INSTALL_SBINDIR=bin -DCMAKE_INSTALL_LIBDIR=lib \
    -DCMAKE_INSTALL_RPATH='$ORIGIN/../lib' -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON \
    -DWITH_WEBSOCKETS=ON -DWITH_WEBSOCKETS_BUILTIN=ON \
    -DWITH_TESTS=OFF -DWITH_DOCS=OFF -DWITH_PLUGINS=OFF -DWITH_CTRL_SHELL=OFF -DWITH_HTTP_API=OFF
cmake --build build/native-mosquitto --parallel 2
cmake --install build/native-mosquitto
