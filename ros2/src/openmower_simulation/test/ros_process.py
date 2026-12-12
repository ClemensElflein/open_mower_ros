"""Start and interrupt isolated ROS test processes without signaling children twice."""

import os
import signal
import subprocess


def start_process(command, log):
    """Start a logged session and disable interactive signal handling for ROS launch."""
    args = list(command)
    if args[:2] == ["ros2", "launch"]:
        args.insert(2, "--noninteractive")
    return subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)


def interrupt_process(process):
    """Let ROS launch forward the interrupt or signal the process group directly."""
    if process.poll() is not None:
        return
    if process.args[:2] == ["ros2", "launch"]:
        # Noninteractive launch forwards SIGINT to each node itself.
        process.send_signal(signal.SIGINT)
    else:
        os.killpg(process.pid, signal.SIGINT)


def check_launch_log(path):
    """Detect child failures even if launch respawned the node or exited successfully."""
    with path.open(errors="replace") as log:
        failures = [line.rstrip() for line in log if "process has died" in line]
    if failures:
        raise RuntimeError(f"Child process failed. Inspect {path}.\n" + "\n".join(failures))
