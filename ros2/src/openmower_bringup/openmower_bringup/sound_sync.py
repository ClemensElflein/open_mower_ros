"""Supervise the offline stock soundctl client for one live V2 hardware session."""

import fcntl
from ipaddress import IPv4Address
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

from .configuration import ConfigError, atomic_write, mapping


#: Maximum status age in seconds for treating the V2 link as live.
LINK_AGE = 2.0
#: Seconds to wait before another synchronization attempt in the same session.
RETRY_DELAY = 20.0
#: Maximum soundctl launches or lock attempts per firmware session.
ATTEMPTS = 3
#: Watchdog timeout in seconds for one soundctl run.
RUN_LIMIT = 300
#: Seconds allowed for graceful shutdown before forcing termination.
STOP_GRACE = 3.0


def sound_parameters(config, source, data, share, comms):
    """Return validated local paths and peer settings, or None when V2 sync is disabled."""
    if config["hardware"]["profile"] != "v2" or comms["profile"] != "v2":
        return None
    settings = mapping(config.get("firmware", {}).get("services", {}).get("sound", {}), "firmware.services.sound")
    enabled = settings.get("enabled", False)
    if type(enabled) is not bool:
        raise ConfigError("firmware.services.sound.enabled must be a YAML boolean")
    if not enabled:
        return None

    def path(key, default):
        """Resolve relative sound paths against the installation settings file."""
        value = settings.get(key, str(default))
        if not isinstance(value, str) or not value.strip() or "\0" in value or "\n" in value:
            raise ConfigError(f"firmware.services.sound.{key} must name a local path")
        chosen = Path(value).expanduser()
        return chosen if chosen.is_absolute() else source.parent / chosen

    installed = share / "config/sounds"
    if "config_file" in settings:
        definition = path("config_file", "")
    else:
        language = settings.get("language", "en")
        if not isinstance(language, str) or not re.fullmatch(r"[a-z]{2}", language):
            raise ConfigError("firmware.services.sound.language must be a two-letter sound definition name")
        definition = installed / f"sounds_{language}.yaml"

    volume = settings.get("volume", -1)
    if type(volume) is not int or not -1 <= volume <= 100:
        raise ConfigError("firmware.services.sound.volume must be -1 or an integer from 0 to 100")

    sound_path = ""
    if "sound_path" in settings:
        sound_path = str(path("sound_path", ""))
    elif definition.parent == installed:
        sound_path = str(share / "sounds")
    bind = comms.get("bind_ip", "127.0.0.1")
    try:
        address = IPv4Address(bind)
        if address.is_unspecified or address.is_multicast:
            raise ValueError
    except (ValueError, TypeError):
        raise ConfigError("V2 sound synchronization needs the explicit mower_comms IPv4 bind address") from None
    try:
        configured_peer = comms.get("peer_ip", "")
        if not isinstance(configured_peer, str):
            raise ValueError
        peer = IPv4Address(configured_peer)
        if peer.is_unspecified or peer.is_multicast or peer.is_loopback or peer.is_reserved or peer == address:
            raise ValueError
    except (ValueError, TypeError):
        raise ConfigError("V2 sound synchronization needs the configured remote mower_comms IPv4 peer") from None
    return {
        "definition": str(definition),
        "sound_ids": str(share / "firmware/sound_service.json"),
        "sounds_dir": str(path("sounds_dir", data / "sounds")),
        "sound_path": sound_path,
        "data_dir": str(data),
        "bind_ip": str(address),
        "peer_ip": str(peer),
        "volume": volume,
    }


def sync_command(params):
    """Build a time-limited soundctl invocation for the configured peer."""
    if not params["peer_ip"]:
        raise ConfigError("V2 sound synchronization requires an explicit firmware peer")
    command = [
        # The independent watchdog bounds an orphaned CLI if the ROS supervisor dies.
        "timeout", "--foreground", f"--kill-after={int(STOP_GRACE)}s", f"{RUN_LIMIT}s",
        "soundctl", "sync", "--log-time=false", "--no-color", "--wait", "30s",
        "--sound-check-timeout", "15s", "--bind", params["bind_ip"], "--peer-ip", params["peer_ip"],
        "--config", params["definition"], "--sound-ids", params["sound_ids"],
        "--sounds-dir", params["sounds_dir"],
    ]
    if params["sound_path"]:
        command.extend(["--sound-path", params["sound_path"]])
    if params["volume"] >= 0:
        command.extend(["--volume", str(params["volume"])])
    return command


class SoundSupervisor:
    """Run one soundctl process at a time and track retries per V2 firmware session."""

    def __init__(self, command, folder, report, log, *, clock=time.monotonic):
        """Set up an idle supervisor with status and log callbacks and a monotonic clock."""
        self.command = command
        self.folder = Path(folder)
        self.report = report
        self.log = log
        self.clock = clock
        self.session = ""
        self.last_online = None
        self.attempts = 0
        self.next_attempt = 0
        self.complete = False
        self.child = None
        self.child_session = None
        self.stop_deadline = None
        self.lock = None
        self.pending = b""
        self.problem = ""
        self.synced = False
        self.missing = 0
        self.code = "WAITING"
        self.reported_missing = 0

    def update_link(self, session, online):
        """Refresh link freshness and reset the retry budget on a new online session."""
        if not online or not session:
            self.last_online = None
            return
        if session != self.session:
            self.session = session
            self.attempts = 0
            self.next_attempt = 0
            self.complete = False
            self.publish("WAITING")
        self.last_online = self.clock()

    def publish(self, code, missing=0):
        """Record and report the current health code and missing clip count."""
        self.code = code
        self.reported_missing = missing
        self.report(code, missing)

    def start(self):
        """Acquire the installation lock and launch soundctl with a nonblocking output pipe."""
        self.attempts += 1
        self.missing = 0
        try:
            self.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
            self.lock = (self.folder / ".sound-sync.lock").open("a")
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.close_lock()
            self.retry("SOUND_SYNC_BUSY")
            return
        except OSError:
            self.close_lock()
            self.retry("SOUND_SYNC_FAILED")
            return

        self.child_session = self.session
        self.pending = b""
        self.problem = ""
        self.synced = False
        try:
            self.child = subprocess.Popen(
                self.command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, start_new_session=True, pass_fds=(self.lock.fileno(),),
            )
        except OSError:
            self.close_lock()
            self.log("Could not start the installed timeout and soundctl executables.")
            self.retry("SOUND_SYNC_FAILED")
            return
        os.set_blocking(self.child.stdout.fileno(), False)
        self.publish("SYNCING")

    def close_lock(self):
        """Close the supervisor's copy of the lock descriptor shared with the child."""
        if self.lock is not None:
            self.lock.close()
            self.lock = None

    def retry(self, code):
        """Report a failed attempt and delay the next one if the session has retries left."""
        self.publish(code, self.missing)
        self.next_attempt = self.clock() + RETRY_DELAY
        self.complete = self.attempts >= ATTEMPTS

    def line(self, line):
        """Interpret one soundctl output line for completion, missing clips and errors."""
        text = line.decode("utf-8", errors="replace")
        if text == "INFO sync complete":
            self.synced = True
        elif text.startswith("WARN skipping a stale render "):
            self.missing += 1
        elif text.startswith("INFO no SoundService reachable"):
            self.problem = "SOUND_DEVICE_UNREACHABLE"
        elif text.startswith(("WARN could not reconnect after the restart", "WARN could not send the master volume")):
            self.problem = "SOUND_VOLUME_UNCONFIRMED"
        # Keep child text in the local journal only, with bounded length and no terminal escapes.
        if text.startswith(("WARN ", "ERROR ", "Error: ")):
            self.log("".join(c for c in text[:512] if c.isprintable()))

    def drain(self, reads=1):
        """Read a bounded batch of child output and retain a partial line for the next tick."""
        for _ in range(reads):
            try:
                chunk = os.read(self.child.stdout.fileno(), 16384)
            except BlockingIOError:
                break
            if not chunk:
                break
            lines = (self.pending + chunk).split(b"\n")
            self.pending = lines.pop()[-2048:]
            for line in lines:
                self.line(line)

    def send(self, signum):
        """Signal the whole child process group, tolerating concurrent exit."""
        try:
            os.killpg(self.child.pid, signum)
        except ProcessLookupError:
            pass

    def reap(self, result, current):
        """Close the exited child's resources and accept results only for the live session."""
        # The exited child can still have a few unread messages in its pipe.
        self.drain(reads=64)
        if self.pending:
            self.line(self.pending)
        self.child.stdout.close()
        self.child = None
        self.close_lock()
        stopped = self.stop_deadline is not None
        self.stop_deadline = None
        if stopped or not current:
            if self.session == self.child_session and not self.complete:
                self.retry("WAITING")
        elif result != 0:
            self.retry("SOUND_SYNC_FAILED")
        elif self.problem == "SOUND_DEVICE_UNREACHABLE":
            self.retry(self.problem)
        elif not self.synced:
            self.retry("SOUND_SYNC_FAILED")
        else:
            self.complete = True
            self.publish(self.problem or ("SOUND_CLIPS_UNAVAILABLE" if self.missing else "READY"), self.missing)

    def tick(self):
        """Poll synchronization, stop stale processes and start eligible attempts."""
        now = self.clock()
        ready = self.last_online is not None and 0 <= now - self.last_online <= LINK_AGE
        if self.child is not None:
            current = ready and self.child_session == self.session
            self.drain()
            result = self.child.poll()
            if result is not None:
                self.reap(result, current)
            elif not current:
                if self.stop_deadline is None:
                    self.send(signal.SIGTERM)
                    self.stop_deadline = now + STOP_GRACE
                elif now >= self.stop_deadline:
                    self.send(signal.SIGKILL)
        if self.child is None and ready and not self.complete and now >= self.next_attempt:
            self.start()

    def close(self):
        """Stop any active process group and release the installation lock on shutdown."""
        if self.child is not None:
            self.send(signal.SIGTERM)
            try:
                self.child.wait(timeout=STOP_GRACE)
            except subprocess.TimeoutExpired:
                self.send(signal.SIGKILL)
                self.child.wait(timeout=1)
            finally:
                self.child.stdout.close()
                self.child = None
        self.close_lock()


def main():
    """Run the ROS sound supervisor until a shutdown signal or ROS context exit."""
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions

    from openmower_interfaces.msg import HardwareStatus

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("openmower_sound_sync")
    params = {name: node.declare_parameter(name, default).value for name, default in {
        "definition": "", "sound_ids": "", "sounds_dir": "", "sound_path": "",
        "data_dir": "", "bind_ip": "", "peer_ip": "", "volume": -1,
    }.items()}
    folder = Path(params["data_dir"]) / "run"
    last_stamp = -1
    last_write = 0.0
    last_report = None
    last_error = False

    def report(code, missing):
        """Write local health on changes and refresh unchanged status every five seconds."""
        nonlocal last_error, last_report, last_write
        now = time.time()
        change = (code, missing)
        if change == last_report and now - last_write < 5:
            return
        last_report, last_write = change, now
        try:
            atomic_write(folder / "sound-health.json", json.dumps({
                "schema": 1, "source": "sound_sync", "at": now, "code": code, "missing": missing,
            }, separators=(",", ":"), allow_nan=False).encode())
        except OSError:
            if not last_error:
                node.get_logger().warning("Could not save local sound synchronization status.")
            last_error = True
        else:
            last_error = False

    supervisor = SoundSupervisor(sync_command(params), folder, report, node.get_logger().warning)

    def status(msg):
        """Accept only fresh, increasing hardware timestamps for session tracking."""
        nonlocal last_stamp
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (node.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= last_stamp or stamp <= 0 or not -0.1 <= age <= LINK_AGE:
            return
        last_stamp = stamp
        supervisor.update_link(msg.session_id, msg.profile == "v2" and msg.online)

    def tick():
        """Advance the supervisor and refresh its on-disk heartbeat."""
        supervisor.tick()
        report(supervisor.code, supervisor.reported_missing)

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(HardwareStatus, "hardware/status", status, qos)
    node.create_timer(0.1, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
    stopping = False

    def request_stop(*_):
        """Let the spin loop finish before cleaning up child processes."""
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        supervisor.close()
        node.destroy_node()
        rclpy.try_shutdown()
