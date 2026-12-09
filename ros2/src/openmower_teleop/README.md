# USB gamepads and manual input

Select the Linux joystick and the matching profile in the installation's `mower_params.yaml`.

```yaml
hardware:
  gamepad:
    enabled: true
    profile: xbox360
    device: /dev/input/by-id/usb-YOUR_CONTROLLER-joystick
```

Supported profiles are `xbox360`, `ps3`, `shield`, `steam_stick`, `steam_touch`, and `switch_pro`. A ROS 1 import preserves `OM_MOWER_GAMEPAD` and uses it to select the profile. Set `enabled: false` to leave the USB driver stopped. With no gamepad setting, fresh installations and the simulator leave it stopped.

The bringup uses ROS 2 `joy_linux` to preserve the deployed Linux axis and button indices. When running in a container, grant the process access to the selected joystick device. A fixed per-controller `/dev/input/by-id` path follows the intended controller on the host. A single `--device` binding may need the container restarted when the device is unplugged and recreated.

## Drive and recording

Enter Recording using the panel or app. Release the gamepad buttons and center the drive axes. Press the profile's deadman with the axes centered, then deflect to drive. Xbox 360 uses A for normal speed and LB for turbo. Both remain subject to the calibrated mission limits. The gamepad has no command to enable the blade.

The recording controls keep the legacy mappings. On Xbox 360, B toggles polygon collection, X samples the dock approach and charging positions on consecutive presses, Y and D-pad up save a navigation area, and Y and D-pad down save a mowing area. Press RB to collect a point during manual collection. Hold LB and press RB to toggle automatic collection. After stopping an outline, toggling collection again begins another polygon for a hole. Finishing a dock saves it and returns to a fresh recording draft. Leave the stick and deadman released while recording button combinations if the controller motion should remain stopped.

The selector accepts one physical or remote source at a time. Release or expiration stops the active source, and the next source needs its own fresh neutral observation. A held input cannot resume after restart, disconnect, or a handoff. The recorder sends button edges to `mission/command` with the current mission revision. The mission and hardware guards still determine whether the mower may move.

## Remote and ROS clients

`cmd_vel_manual` accepts stamped planar twists in `base_link`, using metres per second and radians per second within the mission limits. Send a newly stamped zero twist before requesting motion, maintain a fresh stream while driving, and send zero on release. This is the existing gateway and standalone mission input. In managed bringup the selector publishes to `teleop/selected_cmd_vel`, which is remapped into the mission's guarded manual subscriber. External clients continue publishing to `cmd_vel_manual`.
