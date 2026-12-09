# Perimeter wire docking

Enable perimeter docking with a nonzero mission `perimeter_signal`. Its magnitude selects wire signal 1 or 2 and its sign selects the docking direction. Enable `perimeter_undock` to use the wire for departure.

The installed `perimeter_node` uses the external receiver's ROS 2 interface:

| Name | Interface | Contract |
| --- | --- | --- |
| `/mower/perimeter` | `openmower_interfaces/msg/Perimeter` | Signed `float32` measurements in `left`, `center` and `right`. |
| `/mower_service/perimeter_listen` | `openmower_interfaces/srv/PerimeterControl` | `listen_on` selects 1 or 2 and 0 disables listening. The response is empty. The ROS 1 request field is `listenOn`. |

The mission calls `perimeter/follow_path` with `perimeter_dock:<signal>` or `perimeter_undock:<signal>`. Docking searches across the wire, follows it and stops on measured charge contact. Set `nodes.perimeter.dock_follow_distance` to bound the wire-follow portion in metres. The default is 2.0 m. Undocking reverses 0.5 m, turns inward to calibrate the coils and follows the wire in the reverse direction. Completion requires released station contact and measured displacement from the starting pose of at least the separation between the goal's path endpoints.

The action uses `hardware/status`, `localization/status` and `odom` for current contact and local odometry. It publishes stamped `base_link` commands on `perimeter/cmd_vel`. The mission arbitrates these requests and retains drive authority. The controller commands zero and requests listener deactivation when the goal ends. An unavailable listener is retried and prevents accepting a new goal until deactivation is acknowledged.

The supplier fixture exercises channel selection, line following, contact, measured exit, cancellation, stale and invalid signal handling, stale odometry and listener loss using the installed ROS interfaces. The deployed receiver is supplied separately.
