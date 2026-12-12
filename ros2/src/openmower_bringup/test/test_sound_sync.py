"""Lifecycle and local-only command tests for the V2 sound supervisor."""

import sys
import time

import pytest

from openmower_bringup.sound_sync import SoundSupervisor, sound_parameters, sync_command


def config(profile="v2", **settings):
    """Build a minimal firmware sound configuration for the selected profile."""
    return {"hardware": {"profile": profile}, "firmware": {"services": {"sound": settings}}}


def parameters(tmp, cfg, profile="v2", peer="192.0.2.2"):
    """Resolve the sound command against a temporary installation and test peer."""
    return sound_parameters(cfg, tmp / "config/mower.yaml", tmp / "data", tmp / "share",
                            {"profile": profile, "bind_ip": "192.0.2.1", "peer_ip": peer})


def test_selects_language_volume_private_overlay_and_stock_paths(tmp_path):
    """Check language, zero volume and the order of private and stock sound paths."""
    assert parameters(tmp_path, config("simulation")) is None
    assert parameters(tmp_path, config("v1", enabled=True), "v1") is None
    settings = parameters(tmp_path, config(enabled=True, language="de", volume=0))
    command = sync_command(settings)
    assert command[4:6] == ["soundctl", "sync"]
    assert command[command.index("--config") + 1].endswith("/config/sounds/sounds_de.yaml")
    assert command[command.index("--sound-ids") + 1].endswith("/firmware/sound_service.json")
    assert command[command.index("--sound-path") + 1] == str(tmp_path / "share/sounds")
    assert command[command.index("--sounds-dir") + 1] == str(tmp_path / "data/sounds")
    assert command[command.index("--peer-ip") + 1] == "192.0.2.2"
    assert command[-2:] == ["--volume", "0"]


def test_resolves_custom_config_paths(tmp_path):
    """Resolve relative paths beside the configuration and reject invalid overrides."""
    absolute = parameters(tmp_path, config(enabled=True,
                          config_file="/mnt/mower-config/sounds_fi.yaml"))
    assert absolute["definition"] == "/mnt/mower-config/sounds_fi.yaml"
    custom = parameters(tmp_path, config(enabled=True, config_file="my recordings.yaml",
                        sounds_dir="private recordings", sound_path="shared clips"))
    command = sync_command(custom)
    assert command[command.index("--config") + 1] == str(tmp_path / "config/my recordings.yaml")
    assert command[command.index("--sounds-dir") + 1] == str(tmp_path / "config/private recordings")
    assert command[command.index("--sound-path") + 1] == str(tmp_path / "config/shared clips")
    assert "--volume" not in command
    with pytest.raises(ValueError):
        parameters(tmp_path, config(enabled=True, language="../outside"))
    with pytest.raises(ValueError):
        parameters(tmp_path, config(enabled=True, volume=101))


def test_simulation_ignores_copied_physical_sound_settings(tmp_path):
    """Keep physical sound synchronization off in simulation."""
    cfg = config(enabled=True, volume=42)
    assert parameters(tmp_path, cfg) is not None
    cfg["hardware"].update(profile="simulation", simulation_firmware="v2")
    assert parameters(tmp_path, cfg) is None


@pytest.mark.parametrize("peer", ["", "127.0.0.1", "224.1.2.3", "0.0.0.0", "192.0.2.1", 42])
def test_supervisor_requires_an_explicit_remote_peer(tmp_path, peer):
    """Require a distinct unicast firmware address for sound uploads."""
    with pytest.raises(ValueError, match="remote mower_comms IPv4 peer"):
        parameters(tmp_path, config(enabled=True), peer=peer)


class Clock:
    """Keep retry timing independent of subprocess startup and wall time."""

    value = 20.0

    def __call__(self):
        """Return the simulated time used by the retry timer."""
        return self.value

    def advance(self, delta):
        """Advance the test clock by the given number of seconds."""
        self.value += delta


@pytest.fixture
def make(tmp_path):
    """Provide a supervisor factory and close every worker after the test."""
    supervisors = []

    def fixture(code, *, timeout=None):
        """Run a substitute sound command with a controllable clock and captured output."""
        state, logs = [], []
        clock = Clock()
        command = [sys.executable, "-u", "-c", code]
        if timeout is not None:
            command = ["timeout", "--foreground", str(timeout), *command]
        worker = SoundSupervisor(command, tmp_path, lambda *args: state.append(args), logs.append, clock=clock)
        supervisors.append(worker)
        return worker, clock, state, logs

    yield fixture
    for worker in supervisors:
        worker.close()


def wait(worker, test, timeout=3.0):
    """Tick the supervisor until the expected state or the wall-clock deadline."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        worker.tick()
        if test():
            return
        time.sleep(0.01)
    raise AssertionError(f"Supervisor did not reach expected state, current={worker.code}")


def test_missing_render_reports_partial_success_without_retries(make):
    """Count skipped clips without repeating a completed upload."""
    worker, clock, _, logs = make(
        'print("WARN ignoring a stale render file=covered.mp3"); '
        'print("WARN skipping a stale render file=missing.mp3"); print("INFO sync complete")'
    )
    worker.tick()
    assert worker.child is None
    worker.update_link("one", True)
    wait(worker, lambda: worker.complete)
    assert worker.code == "SOUND_CLIPS_UNAVAILABLE" and worker.missing == 1
    assert any("missing.mp3" in text for text in logs)
    clock.advance(40)
    worker.update_link("one", True)
    worker.tick()
    assert worker.child is None and worker.attempts == 1


def test_reconnect_cancels_stale_worker_before_claiming_again(make):
    """Check that a new session takes ownership only after the previous child exits."""
    worker, _, _, _ = make("import time; time.sleep(30)")
    worker.update_link("one", True)
    worker.tick()
    previous = worker.child
    assert previous is not None
    worker.update_link("two", True)
    wait(worker, lambda: worker.child is not None and worker.child is not previous)
    assert previous.poll() is not None
    assert worker.child_session == "two"


def test_file_lock_excludes_a_second_supervisor(make):
    """Prevent concurrent uploads from two supervisors for the same installation."""
    first, _, _, _ = make("import time; time.sleep(30)")
    second, clock, _, _ = make('print("INFO sync complete")')
    first.update_link("one", True)
    second.update_link("one", True)
    first.tick()
    second.tick()
    assert first.child is not None and second.child is None and second.code == "SOUND_SYNC_BUSY"
    first.close()
    clock.advance(21)
    second.update_link("one", True)
    wait(second, lambda: second.complete)
    assert second.code == "READY"


def test_stale_status_stops_child_and_does_not_restart_while_offline(make):
    """Cancel the upload on link loss and wait for fresh status before retrying."""
    worker, clock, _, _ = make("import time; time.sleep(30)")
    worker.update_link("one", True)
    worker.tick()
    assert worker.child is not None
    clock.advance(2.1)
    wait(worker, lambda: worker.child is None)
    clock.advance(40)
    worker.tick()
    assert worker.child is None
    worker.update_link("one", True)
    worker.tick()
    assert worker.child is not None


def test_no_firmware_audio_and_timeout_have_bounded_retries(make):
    """Check retry limits when the sound service is absent or the child hangs."""
    worker, clock, _, _ = make('print("INFO no SoundService reachable — nothing to configure")')
    for _ in range(3):
        worker.update_link("one", True)
        wait(worker, lambda: worker.child is None and worker.code == "SOUND_DEVICE_UNREACHABLE")
        clock.advance(21)
    assert worker.complete and worker.attempts == 3

    timed, _, _, _ = make("import time; time.sleep(30)", timeout=0.1)
    timed.update_link("one", True)
    wait(timed, lambda: timed.child is None and timed.code == "SOUND_SYNC_FAILED")
    assert timed.attempts == 1


def test_positive_exit_needs_completed_wire_sync(make):
    """Require the completion record even when the child exits successfully."""
    worker, _, _, _ = make('print("program returned before synchronization")')
    worker.update_link("one", True)
    wait(worker, lambda: worker.child is None and worker.code == "SOUND_SYNC_FAILED")
