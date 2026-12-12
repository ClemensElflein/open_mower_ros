"""Linux joystick positions used by the deployed OpenMower gamepad profiles."""

from dataclasses import dataclass
import math


#: Mission command for toggling polygon recording.
POLYGON = ('ToggleRecording', '')
#: Mission command for sampling the dock pose.
DOCK = ('RecordDock', 'sample')
#: Save the current recording as a transit area.
NAVIGATION = ('SaveRecording', 'nav')
#: Save the current recording as a mowing area.
MOWING = ('SaveRecording', 'mow')
#: Request one gamepad-triggered point in the current recording.
SAMPLE = ('SampleRecording', 'gamepad')
#: Toggle automatic collection of recording points.
AUTO = ('ToggleAutomaticCollection', '')
#: Largest absolute normalized axis value treated as centred.
NEUTRAL_AXIS = 0.05


@dataclass(frozen=True)
class Input:
    """Decoded drive rates in m/s and rad/s, arming state and held recording commands."""

    linear: float
    angular: float
    deadman: bool
    centered: bool
    neutral: bool
    commands: frozenset


@dataclass(frozen=True)
class Profile:
    """Linux joystick axis, button and chord indices for one controller layout."""

    deadman: int
    polygon: int
    dock: int
    navigation: tuple
    mowing: tuple
    linear_axis: int = 1
    angular_axis: int = 0
    turbo: int | None = None

    def decode(self, axes, buttons):
        """Validate a joystick report and derive drive rates, neutral state and commands."""
        xbox = self.turbo is not None
        last_axis = max(self.linear_axis, self.angular_axis, 7 if xbox else 0)
        last_button = max(self.deadman, self.polygon, self.dock, *self.navigation, *self.mowing, 5 if xbox else 0)
        if (len(axes) <= last_axis or len(buttons) <= last_button or
                not all(math.isfinite(value) and abs(value) <= 1.001 for value in axes) or
                any(value not in (0, 1) for value in buttons)):
            raise ValueError('incomplete or invalid joystick input')
        commands = set()
        if buttons[self.polygon]:
            commands.add(POLYGON)
        if buttons[self.dock]:
            commands.add(DOCK)
        if xbox:
            if buttons[3] and axes[7] > 0.5:
                commands.add(NAVIGATION)
            if buttons[3] and axes[7] < -0.5:
                commands.add(MOWING)
            if buttons[5]:
                commands.add(AUTO if buttons[4] else SAMPLE)
            linear_scale, angular_scale = (1.0, 3.0) if buttons[self.turbo] else (0.5, 1.5)
            deadman = bool(buttons[self.deadman] or buttons[self.turbo])
            recording_released = not any(buttons[index] for index in (1, 2, 3, 5)) and abs(axes[7]) <= NEUTRAL_AXIS
        else:
            if all(buttons[index] for index in self.navigation):
                commands.add(NAVIGATION)
            if all(buttons[index] for index in self.mowing):
                commands.add(MOWING)
            linear_scale, angular_scale = 1.0, 1.0
            deadman = bool(buttons[self.deadman])
            recording_released = not any(buttons[index] for index in
                                         (self.polygon, self.dock, *self.navigation, *self.mowing))
        # joy_linux can report a tiny overrun when a signed axis reaches -32768.
        linear = max(-1.0, min(1.0, axes[self.linear_axis]))
        angular = max(-1.0, min(1.0, axes[self.angular_axis]))
        centered = abs(linear) <= NEUTRAL_AXIS and abs(angular) <= NEUTRAL_AXIS
        if abs(linear) <= NEUTRAL_AXIS:
            linear = 0.0
        if abs(angular) <= NEUTRAL_AXIS:
            angular = 0.0
        return Input(linear * linear_scale, angular * angular_scale, deadman, centered,
                     centered and not deadman and recording_released, frozenset(commands))


#: Controller layouts indexed by the installation's gamepad profile name.
PROFILES = {
    'xbox360': Profile(0, 1, 2, (3,), (3,), turbo=4),
    'ps3': Profile(0, 1, 2, (3, 13), (3, 14)),
    'shield': Profile(0, 1, 2, (3, 6), (3, 4)),
    'steam_stick': Profile(2, 3, 4, (6, 17), (6, 18)),
    'steam_touch': Profile(14, 3, 4, (6, 17), (6, 18), linear_axis=3, angular_axis=2),
    'switch_pro': Profile(0, 1, 3, (2, 10), (2, 9)),
}
