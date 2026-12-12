"""Keep a bounded local copy of structured bridge health while ROS launch owns it."""

import json
import os
from pathlib import Path


class BridgeLog:
    """Collect V1 bridge health events from launch output in a rotating JSON Lines log."""

    def __init__(self, path, limit=256 * 1024):
        """Set the active log path and rotation threshold in bytes."""
        self.path = Path(path)
        self.limit = limit
        self.partial = b""

    def feed(self, chunk):
        """Buffer incomplete lines and discard malformed or unrelated events."""
        # Launch may deliver a partial line or several records in one event.
        lines = (self.partial + chunk).split(b"\n")
        self.partial = lines.pop()[-8192:]
        for raw in lines:
            if len(raw) > 8192:
                continue
            try:
                event = json.loads(raw)
                if event.get("schema") != 1 or event.get("source") != "openmower-v1-bridge":
                    continue
                self.append((json.dumps(event, separators=(",", ":"), allow_nan=False) + "\n").encode())
            except (ValueError, TypeError, AttributeError, OSError):
                # Local diagnostics must not interrupt control or exhaust disk space.
                continue

    def append(self, body):
        """Rotate once if needed, then append a serialized event including its newline."""
        self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        if self.path.exists() and self.path.stat().st_size + len(body) > self.limit:
            os.replace(self.path, self.path.with_suffix(".jsonl.1"))
        fd = os.open(self.path, os.O_APPEND | os.O_CREAT | os.O_WRONLY, 0o600)
        with os.fdopen(fd, "ab") as stream:
            stream.write(body)
