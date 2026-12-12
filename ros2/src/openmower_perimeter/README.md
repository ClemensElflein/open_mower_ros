# Perimeter wire docking

Supply a separate receiver with these ROS 2 interfaces.
Set `nodes.mission.perimeter_signal` to `1` or `2` for the wire channel. The sign selects the docking direction.
Zero disables wire docking. Set `nodes.mission.perimeter_undock: true` to use the wire for departure.

| Name | Interface | Data |
| --- | --- | --- |
| `/mower/perimeter` | [`Perimeter`](../openmower_interfaces/msg/Perimeter.msg) | Signed `float32` readings in `left`, `center` and `right`. |
| `/mower_service/perimeter_listen` | [`PerimeterControl`](../openmower_interfaces/srv/PerimeterControl.srv) | `listen_on` selects 1 or 2. Zero stops listening. The response is empty. |

The mission calls `/perimeter/follow_path` with one of two controller IDs.

- `perimeter_dock:<signal>` searches across the wire, follows it and stops on charge contact.
  `nodes.perimeter.dock_follow_distance` limits travel along the wire (default 2.0 m).
- `perimeter_undock:<signal>` reverses 0.5 m, turns inward to calibrate the coils and follows the wire in reverse.
  The mower must leave the contacts and move at least the distance between the path endpoints.

[The controller](src/node.cpp) reads `/hardware/status`, `/localization/status` and `/odom`.
It requests velocity in `base_link` on `/perimeter/cmd_vel`. The mission retains drive authority.
At goal end, it commands zero and retries listener deactivation until the receiver confirms it.
It cannot accept a new goal during this wait.

[Tests](test/supplier_test.py) cover channel selection, line following, contact, measured exit, cancellation, stale or invalid signals, stale odometry and listener loss.
