"""Start the closed-loop serial fixture and the standalone bridge on loopback."""
from pathlib import Path
from tempfile import NamedTemporaryFile

from .bridge_log import BridgeLog

#: Latitude in degrees of the simulated V1 GNSS origin.
DATUM_LAT = 50.0
#: Longitude in degrees on the central meridian of UTM zone 32.
DATUM_LONG = 9.0


def apply_v1_profile(params):
    """Configure loopback V1 communications and the matching localization datum in place."""
    params['mower_comms'].update(
        profile='v1', firmware_variant='Simulation', gps_absolute=True,
        gps_baudrate=921600, gps_uart=0, enable_gps=True, bind_ip='127.0.0.1', peer_ip='127.0.0.1',
    )
    params['mower_comms'].setdefault('gps_nmea', False)
    params['localization'].update(
        datum_set=True, datum_lat=DATUM_LAT, datum_long=DATUM_LONG, local_cartesian=False,
    )
    # The simulated RTK fix reports 2 cm uncertainty. The estimator still
    # requires six-sigma separation and signed encoder motion at this baseline.
    params['localization'].setdefault('heading_baseline', 0.25)


def v1_simulation_actions(params, data, bridge_binary, backend="fast"):
    """Connect the serial emulator and bridge through a per-run configuration file."""
    from launch.actions import ExecuteProcess, RegisterEventHandler
    from launch.event_handlers import OnProcessIO
    from launch_ros.actions import Node

    directory = Path(data) / 'run'
    directory.mkdir(mode=0o700, exist_ok=True)
    with NamedTemporaryFile(dir=directory, prefix='v1-simulation-', suffix='.conf', delete=False) as file:
        path = file.name
    bridge = ExecuteProcess(cmd=[bridge_binary, '--config', path], output='screen', respawn=True, respawn_delay=2.0)
    log = BridgeLog(directory / 'v1-health.jsonl')
    comms = params['mower_comms']
    serial = Node(package='openmower_simulation', executable='serial_emulator', output='screen',
                  parameters=[params['simulation'], {key: comms[key] for key in (
                      'commissioned', 'enable_blade', 'wheel_distance_m', 'wheel_ticks_per_m',
                      'linear_mps_per_duty', 'angular_rps_per_duty', 'gps_baudrate', 'gps_nmea',
                  )}, {'blade_target': comms.get('blade_target', 0.65), 'bridge_config': path,
                       'plant_backend': backend,
                       'datum_lat': DATUM_LAT, 'datum_long': DATUM_LONG}])
    partial = b''
    started = False

    def start_bridge(event):
        """Launch the bridge once the emulator emits a complete readiness line."""
        nonlocal partial, started
        if started:
            return []
        lines = (partial + event.text).split(b'\n')
        partial = lines.pop()[-256:]
        if b'V1_SERIAL_READY' not in lines:
            return []
        started = True
        return [bridge]

    return [
        RegisterEventHandler(OnProcessIO(target_action=bridge, on_stdout=lambda event: log.feed(event.text))),
        RegisterEventHandler(OnProcessIO(target_action=serial, on_stdout=start_bridge)),
        serial,
    ]
