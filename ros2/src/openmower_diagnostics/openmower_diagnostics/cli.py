"""Human-readable local status and privacy controls. No ROS runtime is needed."""

import argparse
import json
import os
from pathlib import Path
import sys

from .catalog import FAULTS
from .health import assess, support_view
from .local import json_bytes
from .plot import footprint_svg
from .privacy import LEVELS, Privacy


def render(status, detailed):
    """Print readiness and the first fault, or all observations in detailed mode."""
    print(f"Mower state: {status['state']}")
    if status['mainboard_ready']:
        print('Mainboard ready')
    if status['ready_to_start']:
        print('The mission controller accepts StartMowing.')
    elif not status['faults']:
        print('Waiting for current mowing prerequisites.')
    selected = status['faults'] if detailed else status['faults'][:1]
    for event in selected:
        print(f"\n{event['code']} ({event['severity']})")
        print(event['message'])
        print(f"Affected: {event['capability']}")
        print(f"Next check: {event['check']}")
        print(f"Recovered when: {event['recovery']}")
        if detailed:
            print(f"Last observed {event['age_seconds']:g}s ago by {event['source']}.")
            if event['observed']:
                print(json.dumps(event['observed'], sort_keys=True))
    print('\nMotor stop is unconfirmed by this status check.')
    if detailed and status['native_service']:
        print(f"V1 bridge service: {status['native_service']}")
    if detailed and status['map_revision']:
        print(f"Saved map revision: {status['map_revision']}")


def write_private(path, blob):
    """Create a new owner-only export and sync it before returning."""
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, 'wb') as stream:
        stream.write(blob)
        stream.flush()
        os.fsync(stream.fileno())


def main(args=None):
    """Run a local inspection, support export or telemetry command and return its exit code."""
    parser = argparse.ArgumentParser(description='Inspect OpenMower or control project telemetry locally')
    parser.add_argument('--config', type=Path, default=os.environ.get('OPENMOWER_CONFIG', '/config/mower_params.yaml'))
    parser.add_argument('--data-dir', type=Path, default=os.environ.get('OPENMOWER_DATA_DIR', '/data'))
    parser.add_argument('--map-path', type=Path)
    commands = parser.add_subparsers(dest='operation', required=True)
    for operation in ('status', 'doctor'):
        action = commands.add_parser(operation)
        action.add_argument('--json', action='store_true')
    support = commands.add_parser('support', help='Preview a sanitized support file locally')
    support.add_argument('--output', type=Path, help='Write the same preview JSON to a new private file')
    code = commands.add_parser('fault')
    code.add_argument('code', choices=sorted(FAULTS))
    telemetry = commands.add_parser('telemetry')
    privacy_commands = telemetry.add_subparsers(dest='privacy_operation', required=True)
    privacy_commands.add_parser('get')
    for operation in ('preview', 'set'):
        action = privacy_commands.add_parser(operation)
        action.add_argument('level', choices=LEVELS)
        if operation == 'set':
            action.add_argument('--confirm')
        else:
            action.add_argument('--map-output', type=Path, help='Save the FULL map and trace preview as an SVG')
    options = parser.parse_args(args)
    try:
        if options.operation == 'telemetry':
            p = Privacy(options.config, options.data_dir, options.map_path)
            if options.privacy_operation == 'get':
                value = p.describe()
            elif options.privacy_operation == 'preview':
                value = p.preview(options.level)
                if options.map_output:
                    if value.get('report') is None:
                        raise ValueError('A FULL map preview is unavailable')
                    write_private(options.map_output, footprint_svg(value['report']))
            else:
                value = p.set_level(options.level, options.confirm)
            print(json.dumps(value, indent=2))
        elif options.operation == 'fault':
            entry = FAULTS[options.code]
            print(f'{options.code} ({entry.severity})\n{entry.message}\n{entry.check}\n{entry.recovery}')
        else:
            status = assess(options.config, options.data_dir, options.map_path,
                            include_journal=options.operation != 'status')
            if options.operation == 'support':
                preview = support_view(status)
                print(json.dumps(preview, indent=2))
                if options.output:
                    write_private(options.output, json_bytes(preview))
            elif options.json:
                print(json.dumps(status, indent=2))
            else:
                render(status, detailed=options.operation == 'doctor')
    except OSError:
        print('OpenMower could not read or write the requested local state.', file=sys.stderr)
        return 2
    except (ValueError, RecursionError) as error:
        print(f'OpenMower: {error}', file=sys.stderr)
        return 2
    return 0
