FROM ros:lyrical-ros-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake ninja-build python3-pytest python3-yaml python3-pyproj \
    python3-paho-mqtt python3-shapely mosquitto \
    ros-lyrical-nav2-bringup ros-lyrical-robot-localization ros-lyrical-ros-gz \
    ros-lyrical-diagnostic-updater ros-lyrical-yasmin ros-lyrical-yasmin-ros \
    && rm -rf /var/lib/apt/lists/*
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    python3-venv python3-pip libasio-dev libssl-dev libsqlite3-dev libgeographiclib-dev \
    libeigen3-dev libtinyxml2-dev nlohmann-json3-dev libboost-system-dev libboost-thread-dev \
    ros-lyrical-yasmin-viewer ros-lyrical-yasmin-editor \
    && python3 -m pip wheel --wheel-dir=/opt/openmower/wheels 'cogapp==3.4.1' 'cbor2==5.6.3' \
    && rm -rf /var/lib/apt/lists/*
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-lyrical-diagnostic-aggregator python3-cryptography \
    && python3 -m venv --system-site-packages /opt/openmower/importer \
    && /opt/openmower/importer/bin/pip install --no-cache-dir 'rosbags==0.11.11' \
    && python3 -c "import site, pathlib; p=pathlib.Path(site.getsitepackages()[0]); p.mkdir(parents=True,exist_ok=True); p.joinpath('openmower-importer.pth').write_text(str(next(pathlib.Path('/opt/openmower/importer/lib').glob('python*/site-packages')))+'\n')" \
    && rm -rf /var/lib/apt/lists/*
ENV PIP_FIND_LINKS=/opt/openmower/wheels PIP_NO_INDEX=1
