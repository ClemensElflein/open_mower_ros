# OpenMower ROS 2 communications

The `mower_comms` executable uses one pinned xbot transport context for either the V1 bridge or V2 firmware. It owns separate ROS nodes for meta, emergency, differential drive, blade, power, IMU, the high-level panel, and optional GPS, BMS and input services. Use bringup to select `profile`, model calibration, an explicit `bind_ip` and `peer_ip`, and the persistent `emergency_latch_file`.

`hardware/status` exposes the live session, readiness, emergency and measured blade feedback. The final writer accepts stamped `hardware/command` permits for the active session and requires an increasing sequence and timestamp. Permits expire after 250 ms on a steady clock. Acknowledgement through `hardware/acknowledge` waits for fresh cleared firmware evidence. A subsequent permit is required before motion can resume. `commissioned` and `enable_blade` default false.

Sensors publish on `hardware/imu`, `hardware/twist`, `hardware/battery`, `hardware/fix` and `hardware/gnss_local` as applicable. `hardware/rtcm` accepts byte arrays. Panel and input actions use `mission/command`; results appear on `hardware/panel_result`. The V2 input configuration is JSON with the legacy driver groups and per-button action mappings. Pack identity on `hardware/bms_identity` is transient-local and becomes empty when telemetry or the pack RPC goes stale.
