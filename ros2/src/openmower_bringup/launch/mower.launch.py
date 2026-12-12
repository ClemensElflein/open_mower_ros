"""Launch one mower installation using its hardware or simulation profile."""

from pathlib import Path
from tempfile import NamedTemporaryFile
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessIO
from launch.logging import get_logger
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from openmower_bringup.configuration import (
    ConfigError,
    atomic_write,
    fsync_directory,
    input_configuration,
    native_bridge_settings,
    read_yaml,
)
from openmower_bringup.bridge_log import BridgeLog
from openmower_bringup.recording import recorder_commands
from openmower_bringup.runtime import runtime
from openmower_bringup.sound_sync import sound_parameters


def share(package):
    """Resolve the installed share directory for a ROS package."""
    return Path(get_package_share_directory(package))


def seed_simulation_map(path, seed):
    """Install a complete starter map only if the destination is still free."""
    # A simultaneous bringup must never replace a user-created map.
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent) as tmp:
        tmp.write(seed.read_bytes())
        tmp.flush()
        os.fsync(tmp.fileno())
        try:
            os.link(tmp.name, path)
        except FileExistsError:
            return
        fsync_directory(path.parent)


def start(context):
    """Resolve launch options, prepare installation files and select the profile's nodes."""
    option = lambda key: LaunchConfiguration(key).perform(context)
    config_path = Path(option("config")).expanduser().resolve()
    cfg = read_yaml(config_path)
    simulated_firmware = option("simulation_firmware") or cfg.get("hardware", {}).get(
        "simulation_firmware", "v2"
    )
    if cfg.get("hardware", {}).get("profile") == "simulation":
        cfg["hardware"]["simulation_firmware"] = simulated_firmware
    profile = cfg.get("hardware", {}).get("profile")
    simulated = profile == "simulation"
    start_broker = option("start_sim_broker") == "true"
    if start_broker and not simulated:
        raise ConfigError("Hardware uses the host MQTT broker. Set nodes.gateway.mqtt_host and disable start_sim_broker.")
    plant_backend = option("plant_backend")
    map_derived_yard = simulated and plant_backend == "gazebo" and option("simulation_yard") != "synthetic"
    bridge_binary = option("v1_bridge_binary")
    if bridge_binary == "openmower-v1-bridge":
        bundled = Path(get_package_prefix("openmower_bringup")) / "bin" / bridge_binary
        if bundled.is_file():
            bridge_binary = str(bundled)
    # Keep Gazebo's map-derived yard separate from the synthetic simulation fixture.
    if simulated:
        default_data_name = "ros2-gazebo" if map_derived_yard else "ros2-simulation"
        default_data = Path.home() / ".local/share/openmower" / default_data_name
    else:
        default_data = Path("/var/lib/openmower/data")
    data = Path(option("data_dir") or default_data).expanduser()
    if not data.is_absolute():
        raise ConfigError("data_dir must be an absolute installation directory")
    data.mkdir(mode=0o700, parents=True, exist_ok=True)
    params = runtime(cfg, data, plant_backend=plant_backend)
    input_config = input_configuration(cfg, config_path)
    if input_config:
        params["mower_comms"]["input_config_file"] = input_config
    common = {"use_sim_time": simulated and plant_backend == "gazebo"}
    actions = []
    try:
        recordings = recorder_commands(cfg, data, use_sim_time=common["use_sim_time"])
    except OSError as error:
        get_logger("openmower_bringup.recording").warning(f"Cannot initialize diagnostic recordings. {error}")
    else:
        actions.extend(ExecuteProcess(cmd=cmd, output="screen") for cmd in recordings)
    if start_broker:
        actions.append(
            ExecuteProcess(
                cmd=["mosquitto", "-c", str(share("openmower_bringup") / "config/simulation-mosquitto.conf")],
                output="screen",
            )
        )

    def node(package, executable, values, *, respawn=True):
        """Apply the shared clock setting and optional two-second respawn delay."""
        return Node(package=package, executable=executable, output="screen", parameters=[values, common],
                    respawn=respawn, respawn_delay=2.0)

    def include(package, filename, args):
        """Pass arguments to a Python launch file from an installed package."""
        src = PythonLaunchDescriptionSource(str(share(package) / "launch" / filename))
        return IncludeLaunchDescription(src, launch_arguments=args.items())

    if simulated:
        simulation = params["simulation"]
        initial_pose = simulation.get("initial_pose")
        if initial_pose is not None and plant_backend == "gazebo" and not map_derived_yard:
            raise ConfigError("nodes.simulation.initial_pose requires a map-derived yard with Gazebo")
        map_path = Path(params["map"]["path"]).expanduser().resolve()
        seed = "starter-garden-map.json" if map_derived_yard else "simulation-map.json"
        if not map_path.exists():
            seed_simulation_map(map_path, share("openmower_bringup") / "config" / seed)
        plant_args = {"plant_backend": plant_backend, "gazebo_gui": option("gazebo_gui")}
        if map_derived_yard:
            from openmower_bringup.gazebo_yard import prepare_gazebo_yard

            template = share("openmower_simulation") / "worlds/mower_yard.sdf"
            world, dock = prepare_gazebo_yard(map_path, template, data / "run", simulation)
            simulation.update(dock)
            plant_args.update(gazebo_world=str(world), **{key: str(value) for key, value in dock.items()})
        elif plant_backend == "fast":
            plant_args.update({key: str(value) for key, value in simulation.items()
                               if key in ("dock_x", "dock_y", "dock_yaw")})
            if initial_pose is not None:
                plant_args["initial_pose"] = yaml.safe_dump(initial_pose, default_flow_style=True).strip()

        # V1 uses the serial emulator and native bridge. Gazebo supplies only the plant.
        if simulated_firmware == "v1":
            from openmower_bringup.v1_simulation import v1_simulation_actions

            if plant_backend == "gazebo":
                actions.append(
                    include(
                        "openmower_simulation", "plant.launch.py",
                        {**plant_args, "serial_firmware": "true"},
                    )
                )
            actions.extend(v1_simulation_actions(params, data, bridge_binary, plant_backend))
        else:
            actions.append(
                include(
                    "openmower_simulation",
                    "plant.launch.py",
                    {**plant_args, "bind_ip": "127.0.0.1"},
                )
            )
    elif profile == "v1" and option("start_v1_bridge") == "true":
        bridge = data / "run/v1-bridge.conf"
        atomic_write(bridge, native_bridge_settings(cfg).encode())
        process = ExecuteProcess(cmd=[bridge_binary, "--config", str(bridge)], output="screen",
                                 respawn=True, respawn_delay=2.0)
        log = BridgeLog(data / "run/v1-health.jsonl")
        actions.extend(
            [
                RegisterEventHandler(
                    OnProcessIO(target_action=process, on_stdout=lambda event: log.feed(event.text))
                ),
                process,
            ]
        )
    actions.extend(
        [
            node("mower_comms", "mower_comms", params["mower_comms"]),
            node("openmower_localization", "reference_node", params["localization"]),
            node("openmower_map", "map_server", params["map"]),
            node("openmower_coverage", "coverage_server", params["coverage"]),
        ]
    )
    try:
        sound = sound_parameters(cfg, config_path, data, share("openmower_bringup"), params["mower_comms"])
    except ConfigError as error:
        get_logger("openmower_bringup.sound").warning(str(error))
    else:
        if sound is not None:
            actions.append(node("openmower_bringup", "sound_sync", sound, respawn=False))
    # Route manual input through teleop so only the selected source reaches the mission.
    if option("start_mission") == "true":
        actions.extend([
            node("openmower_teleop", "teleop_node", params["teleop"]),
            Node(package="openmower_mission", executable="mission_node", output="screen", respawn=True, respawn_delay=2.0,
                 parameters=[params["mission"], common],
                 remappings=[("cmd_vel_manual", "teleop/selected_cmd_vel")]),
        ])
        if params["gamepad"]["enabled"]:
            actions.append(Node(
                package="joy_linux", executable="joy_linux_node", name="physical_gamepad", output="screen",
                remappings=[("joy", "teleop/joy")], respawn=True, respawn_delay=1.0,
                parameters=[{"dev": params["gamepad"]["device"], "dev_ff": "", "deadzone": 0.05, "autorepeat_rate": 25.0,
                             "coalesce_interval": 0.01, "sticky_buttons": False, "default_trig_val": True}, common],
            ))
    if params["localization"].get("comparison_inputs", False):
        actions.append(
            include(
                "openmower_localization",
                "comparison.launch.py",
                {"use_sim_time": str(common["use_sim_time"]).lower()},
            )
        )
    if option("start_gateway") == "true":
        params["gateway"].update(
            config_path=str(config_path),
            data_dir=str(data),
            map_path=params["map"]["path"],
            preview_provider_action=params["coverage"].get("provider_action", "coverage/providers/slic3r"),
        )
        actions.append(node("openmower_gateway", "mqtt_gateway", params["gateway"]))
    if option("start_diagnostics") == "true":
        actions.append(
            node(
                "openmower_diagnostics",
                "diagnostics_node",
                dict(
                    config_path=str(config_path),
                    data_dir=str(data),
                    map_path=params["map"]["path"],
                    ntrip_enabled=bool(params["ntrip"].get("host")) and not simulated,
                ),
            )
        )
        actions.append(
            Node(
                package="diagnostic_aggregator",
                executable="aggregator_node",
                name="analyzer",
                parameters=[str(share("openmower_diagnostics") / "config/aggregator.yaml"), common],
            )
        )
    if params["mission"].get("perimeter_signal", 0):
        actions.append(node("openmower_perimeter", "perimeter_node", params["perimeter"]))
    if params["coverage"].get("provider_action", "coverage/providers/slic3r") == "coverage/providers/slic3r":
        actions.append(node("openmower_coverage", "slic3r_provider", {}))
    if params["coverage"].get("provider_action") == "coverage/providers/fields2cover":
        actions.append(node("openmower_coverage", "fields2cover_provider", {}))
    if params["coverage"].get("provider_action") == "coverage/providers/example":
        actions.append(node("openmower_coverage", "example_provider", {}))
    nav_args = {str(k): str(v) for k, v in params["navigation"].items()}
    nav_args["use_sim_time"] = str(common["use_sim_time"]).lower()
    nav_args["standalone"] = "false"
    if simulated:
        # Discovery during simultaneous simulator startup can outlast Nav2's
        # default bond handshake on a shared CI runner.
        nav_args.setdefault("bond_timeout", "12.0")
    actions.append(include("openmower_navigation", "navigation.launch.py", nav_args))
    if params["ntrip"].get("host") and not simulated:
        actions.append(node("openmower_ntrip", "ntrip_node", params["ntrip"]))
    return actions


def generate_launch_description():
    """Declare mower launch options and defer profile selection until launch time."""
    root = share("openmower_bringup")
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=str(root / "config/simulation.yaml")),
            DeclareLaunchArgument(
                "data_dir", default_value="",
                description="Installation data directory. Defaults to /var/lib/openmower/data for hardware and "
                            "a local demo directory for simulation.",
            ),
            DeclareLaunchArgument("plant_backend", default_value="fast", choices=["fast", "gazebo"]),
            DeclareLaunchArgument(
                "simulation_yard", default_value="auto", choices=["auto", "starter", "synthetic"],
                description="Gazebo yard. Use the saved map and seed the starter garden on a fresh install, "
                            "or select the small synthetic test fixture.",
            ),
            DeclareLaunchArgument(
                "gazebo_gui", default_value="false", choices=["true", "false"],
                description="Open the live Gazebo yard view with the simulation profile and Gazebo plant.",
            ),
            DeclareLaunchArgument("simulation_firmware", default_value="", choices=["", "v1", "v2"]),
            DeclareLaunchArgument("start_v1_bridge", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("start_mission", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("start_gateway", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("start_sim_broker", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("start_diagnostics", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("v1_bridge_binary", default_value="openmower-v1-bridge"),
            OpaqueFunction(function=start),
        ]
    )
