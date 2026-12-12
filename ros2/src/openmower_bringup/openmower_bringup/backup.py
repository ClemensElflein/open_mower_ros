"""Private, verified backup and restore, independent of ROS and telemetry."""

import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import stat
import tempfile
import zipfile

from .configuration import ConfigError, fsync_directory


def _files(roots):
    """Index persistent files by archive path and capture metadata for change detection."""
    entries = {}
    for name, root in roots.items():
        if not root.is_dir():
            raise ConfigError(f"Missing {name} directory")
        for path in sorted(root.rglob("*")):
            if name == "data" and path.relative_to(root).parts[0] in ("run", "hardware-emergency"):
                continue
            if path.is_symlink():
                raise ConfigError(f"{name} contains a symlink. Back up its target explicitly.")
            if path.is_dir() or path.name.endswith(".lock"):
                continue
            s = path.stat()
            if not stat.S_ISREG(s.st_mode):
                raise ConfigError(f"{name} contains a non-file entry")
            entries[f"{name}/{path.relative_to(root)}"] = (path, s.st_ino, s.st_size, s.st_mtime_ns)
    return entries


def _copy(source, target):
    """Stream bytes to the target and return their hexadecimal SHA-256 digest."""
    digest = hashlib.sha256()
    while chunk := source.read(1024 * 1024):
        digest.update(chunk)
        target.write(chunk)
    return digest.hexdigest()


def backup(config_dir, data_dir, destination):
    """Publish a new ZIP with checksums only if the source inventory stays stable."""
    roots = {"config": Path(config_dir).resolve(), "data": Path(data_dir).resolve()}
    out = Path(destination).resolve()
    if (
        any(out.is_relative_to(r) for r in roots.values())
        or roots["config"].is_relative_to(roots["data"])
        or roots["data"].is_relative_to(roots["config"])
    ):
        raise ConfigError("Use separate config and data directories and a backup path outside both")
    if out.exists():
        raise ConfigError("Choose a new backup filename")
    out.parent.mkdir(parents=True, exist_ok=True)
    before = _files(roots)
    fd, tmp = tempfile.mkstemp(dir=out.parent)
    os.close(fd)
    try:
        hashes = {}
        with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_DEFLATED) as archive:
            for name, (path, *_) in before.items():
                with path.open("rb") as src, archive.open(name, "w", force_zip64=True) as dst:
                    hashes[name] = _copy(src, dst)
            if _files(roots) != before:
                raise ConfigError("Data changed during backup. Stop the application and retry.")
            archive.writestr("manifest.json", json.dumps({"version": 1, "sha256": hashes}, sort_keys=True))
        with open(tmp, "rb") as f:
            os.fsync(f.fileno())
        os.link(tmp, out)
        fsync_directory(out.parent)
    finally:
        Path(tmp).unlink(missing_ok=True)


def restore(archive_path, destination):
    """Verify member paths and checksums before publishing a new installation directory."""
    out = Path(destination).absolute()
    if out.exists():
        raise ConfigError("Restore into a new directory so the current installation stays available")
    out.parent.mkdir(parents=True, exist_ok=True)
    temp = Path(tempfile.mkdtemp(dir=out.parent))
    try:
        with zipfile.ZipFile(archive_path) as archive:
            names = archive.namelist()
            if len(names) != len(set(names)) or "manifest.json" not in names:
                raise ConfigError("Incomplete or ambiguous backup manifest")
            manifest = json.loads(archive.read("manifest.json"))
            hashes = manifest.get("sha256", {})
            if manifest.get("version") != 1 or set(names) != set(hashes) | {"manifest.json"}:
                raise ConfigError("Backup contents disagree with the manifest")
            for base in ("config", "data"):
                (temp / base).mkdir(mode=0o700)
            for name, expected in hashes.items():
                path = PurePosixPath(name)
                if (
                    len(path.parts) < 2
                    or path.parts[0] not in ("config", "data")
                    or ".." in path.parts
                    or path.as_posix() != name
                ):
                    raise ConfigError("Invalid backup member path")
                dest = temp / path
                dest.parent.mkdir(parents=True, exist_ok=True)
                with archive.open(name) as src, dest.open("xb") as dst:
                    if _copy(src, dst) != expected:
                        raise ConfigError("A restored file failed its checksum")
                    os.fchmod(dst.fileno(), 0o600)
                    dst.flush()
                    os.fsync(dst.fileno())
        for root, _, _ in os.walk(temp, topdown=False):
            fsync_directory(root)
        os.rename(temp, out)
        fsync_directory(out.parent)
    finally:
        if temp.exists():
            shutil.rmtree(temp)
