ARG OPENMOWER_TOOLCHAIN=openmower-ros2-toolchain:local
FROM ${OPENMOWER_TOOLCHAIN} AS tools

FROM ros:lyrical-ros-base AS runtime
# Mosquitto runs only under the simulate entry point. Hardware uses the host broker.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    libgeographiclib26 libtinyxml2-11 python3-cryptography python3-numpy \
    python3-paho-mqtt python3-pyproj python3-shapely python3-yaml \
    mosquitto ros-lyrical-nav2-bringup ros-lyrical-robot-localization ros-lyrical-ros-gz \
    ros-lyrical-diagnostic-updater ros-lyrical-diagnostic-aggregator ros-lyrical-joy-linux \
    ros-lyrical-yasmin ros-lyrical-yasmin-ros ros-lyrical-yasmin-viewer \
    'ros-lyrical-fields2cover=2.1.1-*' && rm -rf /var/lib/apt/lists/*
COPY --from=tools /usr/local/bin/openmower-telemetry-codec /usr/local/bin/openmower-low-telemetry /usr/local/bin/soundctl /usr/local/bin/
RUN useradd --uid 10001 --create-home --home-dir /home/openmower --shell /bin/bash openmower \
    && install -d -o openmower -g openmower /var/lib/openmower/data /var/lib/openmower/safety \
       /home/openmower/.local/share/openmower

FROM runtime
ARG OPENMOWER_REVISION
LABEL org.opencontainers.image.title="OpenMower ROS 2" \
      org.opencontainers.image.source="https://github.com/ClemensElflein/open_mower_ros" \
      org.opencontainers.image.revision="${OPENMOWER_REVISION}"
# The named build context is the exact colcon install exercised on this architecture.
COPY --from=installed / /opt/openmower/install/
RUN sha256sum --check /opt/openmower/install/.openmower-package/companions.sha256
COPY --chmod=755 mower-entrypoint /usr/local/bin/mower-entrypoint
ENV HOME=/home/openmower \
    OPENMOWER_CONFIG=/etc/openmower/mower_params.yaml \
    OPENMOWER_DATA_DIR=/var/lib/openmower/data
USER openmower
WORKDIR /home/openmower
ENTRYPOINT ["/usr/local/bin/mower-entrypoint"]
CMD ["mower"]
