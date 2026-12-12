"""Local commands for mower setup, configuration checks and installation backups."""

import argparse
import json
from pathlib import Path
import sys
import zipfile

from .backup import backup, restore
from .configuration import (
    ConfigError,
    atomic_write,
    input_configuration,
    native_bridge_settings,
    read_yaml,
    validate,
    write_config,
)


def main(args=None):
    """Run a local settings or backup command and return exit code 2 on a handled error."""
    parser = argparse.ArgumentParser(description="Manage local OpenMower settings and backups")
    command = parser.add_subparsers(dest="operation", required=True)
    init = command.add_parser("init", help="Create an uncommissioned hardware configuration")
    init.add_argument("destination", type=Path)
    init.add_argument("--hardware", choices=("v1", "v2"), required=True)
    init.add_argument("--model")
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
    opts = parser.parse_args(args)
    try:
        if opts.operation == "init":
            from ament_index_python.packages import get_package_share_directory

            stock = Path(get_package_share_directory("openmower_bringup")) / "config"
            cfg = read_yaml(stock / f"hardware-{opts.hardware}.yaml")
            if opts.model is not None:
                cfg["hardware"]["model"] = opts.model
            print("Configuration revision", write_config(opts.destination, cfg))
        elif opts.operation == "check":
            cfg = validate(read_yaml(opts.config))
            input_configuration(cfg, opts.config)
            print("Valid configuration for", cfg["hardware"]["model"])
        elif opts.operation == "render-v1":
            cfg = validate(read_yaml(opts.config))
            if cfg["hardware"]["profile"] != "v1":
                raise ConfigError("The selected configuration is not for a V1 mower")
            atomic_write(opts.output, native_bridge_settings(cfg).encode())
        elif opts.operation == "backup":
            backup(opts.config_dir, opts.data_dir, opts.archive)
        else:
            restore(opts.archive, opts.destination)
            print("Restored into a separate directory. Review before selecting it for bringup.")
    except (OSError, ValueError, zipfile.BadZipFile, json.JSONDecodeError) as error:
        print(f"Settings error: {error}", file=sys.stderr)
        return 2
    return 0
