FROM ros:lyrical-ros-base AS ros-runtime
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

FROM rust:1.96-bookworm AS telemetry-build
RUN apt-get update && apt-get install -y --no-install-recommends cmake && rm -rf /var/lib/apt/lists/*
ENV CARGO_TARGET_DIR=/build CARGO_BUILD_JOBS=3
COPY ros2/src/openmower_diagnostics/telemetry_codec /src/ohttp
COPY ros2/src/openmower_diagnostics/low_codec /src/dap
RUN cargo build --release --locked --manifest-path /src/ohttp/Cargo.toml \
    && cargo test --release --locked --manifest-path /src/dap/Cargo.toml \
    && cargo build --release --locked --manifest-path /src/dap/Cargo.toml

FROM golang:1.27 AS sound-build
WORKDIR /workspace/utils/soundctl
COPY utils/soundctl/go.mod utils/soundctl/go.sum ./
COPY utils/soundctl/third_party/xbot-go/go.mod ./third_party/xbot-go/go.mod
RUN go mod download
COPY utils/soundctl/ ./
COPY services/sound_service.json /workspace/services/sound_service.json
COPY sounds/ /workspace/sounds/
COPY src/open_mower/params/sounds_*.yaml /workspace/src/open_mower/params/
RUN go test ./... && CGO_ENABLED=0 go build -trimpath -o /out/soundctl ./cmd/soundctl

FROM ros-runtime
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    python3-matplotlib python3-websockets ros-lyrical-joy-linux ros-lyrical-rmw-cyclonedds-cpp \
    'ros-lyrical-fields2cover=2.1.1-*' && rm -rf /var/lib/apt/lists/*
COPY --from=telemetry-build /build/release/openmower-telemetry-codec /usr/local/bin/
COPY --from=telemetry-build /build/release/openmower-low-telemetry /usr/local/bin/
COPY --from=sound-build /out/soundctl /usr/local/bin/
ENV OPENMOWER_TEST_OHTTP_CODEC=/usr/local/bin/openmower-telemetry-codec \
    OPENMOWER_TEST_LOW_CODEC=/usr/local/bin/openmower-low-telemetry \
    OPENMOWER_BUILD_FIELDS2COVER=ON
