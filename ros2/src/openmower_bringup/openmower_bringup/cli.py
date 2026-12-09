import argparse
import json
from pathlib import Path
import sys
import zipfile

from .backup import backup, restore
from .legacy_data import import_checkpoint
from .configuration import (
    ConfigError,
    atomic_write,
    import_legacy,
    native_bridge_settings,
    read_yaml,
    validate,
    write_config,
)


def main(args=None):
    parser = argparse.ArgumentParser(description="Manage local OpenMower settings and backups")
    command = parser.add_subparsers(dest="operation", required=True)
    importer = command.add_parser("import", help="Import ROS 1 YAML or a literal environment export")
    importer.add_argument("source", type=Path)
    importer.add_argument("destination", type=Path)
    importer.add_argument("--model", required=True)
    importer.add_argument("--hardware", choices=("v1", "v2"), required=True)
    importer.add_argument("--esc", default="xesc_mini")
    importer.add_argument("--shell", type=Path)
    importer.add_argument("--legacy-resources", type=Path)
    check = command.add_parser("check")
    check.add_argument("config", type=Path)
    bridge = command.add_parser("render-v1")
    bridge.add_argument("config", type=Path)
    bridge.add_argument("output", type=Path)
    save = command.add_parser("backup")
    for name in ("config_dir", "data_dir", "archive"):
        save.add_argument(name, type=Path)
    load = command.add_parser("restore")
    load.add_argument("archive", type=Path)
    load.add_argument("destination", type=Path)
    migrate = command.add_parser("import-data", help="Import a copy of the old map, job and MQTT history")
    migrate.add_argument("directory", type=Path)
    opts = parser.parse_args(args)
    try:
        if opts.operation == "import":
            stock = opts.legacy_resources
            if stock is None:
                from ament_index_python.packages import get_package_share_directory

                stock = Path(get_package_share_directory("openmower_bringup")) / "legacy"
            cfg = import_legacy(opts.source, opts.model, opts.hardware, opts.esc, stock, opts.shell)
            print("Configuration revision", write_config(opts.destination, cfg))
        elif opts.operation == "check":
            cfg = validate(read_yaml(opts.config))
            print("Valid configuration for", cfg["hardware"]["model"])
        elif opts.operation == "render-v1":
            cfg = validate(read_yaml(opts.config))
            if cfg["hardware"]["profile"] != "v1":
                raise ConfigError("The selected configuration is not for a V1 mower")
            atomic_write(opts.output, native_bridge_settings(cfg).encode())
        elif opts.operation == "backup":
            backup(opts.config_dir, opts.data_dir, opts.archive)
        elif opts.operation == "import-data":
            from openmower_map.import_bag import import_map

            from .legacy_history import import_history

            if (opts.directory / "map.json").exists() or (opts.directory / "map.bag").exists():
                print(import_map(opts.directory))
            marker = import_checkpoint(opts.directory)
            if marker:
                print("Unverified ROS 1 job preserved. Select RestartArea or DiscardJob.")
            counts = import_history(opts.directory)
            if counts is not None:
                print(f"Imported {counts['events']} events and {counts['points']} position points.")
        else:
            restore(opts.archive, opts.destination)
            print("Restored into a separate directory. Review before selecting it for bringup.")
    except (OSError, ValueError, zipfile.BadZipFile, json.JSONDecodeError) as error:
        print(f"Settings error: {error}", file=sys.stderr)
        return 2
    return 0
