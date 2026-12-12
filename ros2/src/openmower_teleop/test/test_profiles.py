import pytest

from openmower_teleop.profiles import AUTO, DOCK, MOWING, NAVIGATION, POLYGON, SAMPLE, PROFILES


@pytest.mark.parametrize('name,axes,deadman,polygon,dock,nav,mow', [
    ('ps3', (1, 0), 0, 1, 2, (3, 13), (3, 14)),
    ('shield', (1, 0), 0, 1, 2, (3, 6), (3, 4)),
    ('steam_stick', (1, 0), 2, 3, 4, (6, 17), (6, 18)),
    ('steam_touch', (3, 2), 14, 3, 4, (6, 17), (6, 18)),
    ('switch_pro', (1, 0), 0, 1, 3, (2, 10), (2, 9)),
])
def test_linux_positions(name, axes, deadman, polygon, dock, nav, mow):
    """Check axis and button mappings against the Linux joystick event order."""
    profile = PROFILES[name]
    axis = [0.0] * 10
    axis[axes[0]], axis[axes[1]] = 0.35, -0.75
    buttons = pressed(deadman)
    move = profile.decode(axis, buttons)
    assert move.deadman and (move.linear, move.angular) == (0.35, -0.75)
    for chord, expected in ([polygon], POLYGON), ([dock], DOCK), (nav, NAVIGATION), (mow, MOWING):
        assert profile.decode(axis, pressed(*chord)).commands == {expected}
    assert profile.decode([0.0] * 10, pressed()).neutral
    assert not profile.decode([0.0] * 10, pressed(*nav[:1])).neutral


def pressed(*indices):
    """Form a joystick button vector with only the requested indices active."""
    return [int(index in indices) for index in range(21)]


def test_xbox_turbo_hat_and_sample_buttons():
    """Check Xbox speed selection, directional pad and recording combinations."""
    profile = PROFILES['xbox360']
    axis = [0.0] * 8
    axis[1], axis[0] = 0.5, 0.25
    regular = profile.decode(axis, pressed(0))
    turbo = profile.decode(axis, pressed(4))
    assert regular.deadman and (regular.linear, regular.angular) == (0.25, 0.375)
    assert turbo.deadman and (turbo.linear, turbo.angular) == (0.5, 0.75)
    assert profile.decode(axis, pressed(5)).commands == {SAMPLE}
    assert profile.decode(axis, pressed(4, 5)).commands == {AUTO}
    axis[7] = 1.0001
    assert profile.decode(axis, pressed(3)).commands == {NAVIGATION}
    axis[7] = -1.0
    assert profile.decode(axis, pressed(3)).commands == {MOWING}
    with pytest.raises(ValueError):
        profile.decode(axis[:4], pressed(0))
    with pytest.raises(ValueError):
        profile.decode([float('nan'), *axis[1:]], pressed(0))
