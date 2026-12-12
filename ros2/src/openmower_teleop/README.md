# USB gamepads and manual input

In [`mower_params.yaml`](../../docs/installation.md), set the Linux joystick and profile.
The default installation and simulation leave the USB driver off.

```yaml
hardware:
  gamepad:
    enabled: true
    profile: xbox360
    device: /dev/input/by-id/usb-YOUR_CONTROLLER-joystick
```

[Profiles](openmower_teleop/profiles.py) include `xbox360`, `ps3`, `shield`, `steam_stick`, `steam_touch` and `switch_pro`.
Set `enabled: false` to stop using USB input.
Bringup uses `joy_linux` to keep Linux axis and button indices.
Give the container access to the selected device. After reconnecting a controller, you may need to restart a container with a single `--device` binding.

## Drive and record

1. Enter [Recording](../openmower_mission/README.md#recording-areas-and-docks) from the panel or app.
2. Release the buttons and centre the axes.
3. Hold the drive button with the axes centred. Then move the stick.

| Xbox 360 control | Action |
| --- | --- |
| A or LB | Hold for normal speed or turbo. Both obey the mission limits. |
| B | Start or stop a polygon. Start again after the outline to add a hole. |
| RB | Collect one point in manual mode. |
| LB + RB | Change between manual and automatic collection. |
| X | Press once at the approach and again at the charging pose. The second press saves the dock and opens a new draft. |
| Y + D-pad up | Save a navigation area. |
| Y + D-pad down | Save a mowing area. |

Keep the stick centred during recording commands. The gamepad cannot start the blade.
The recorder sends button changes to `/mission/command` with the current mission revision.

## Remote and ROS clients

Publish `geometry_msgs/msg/TwistStamped` on `/cmd_vel_manual` in `base_link`.
Use planar velocities in m/s and rad/s within mission limits.
Send a new zero command first, maintain a fresh stream while driving and send zero on release.

The selector accepts one physical or remote source at a time.
Release or expiry stops that source. Each new source needs a fresh neutral input, including after restart or disconnect.
Bringup routes `/teleop/selected_cmd_vel` to the mission. Standalone mission clients use `/cmd_vel_manual` directly.
The mission and hardware checks apply to both paths.
