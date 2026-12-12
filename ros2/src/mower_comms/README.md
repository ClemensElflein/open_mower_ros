# ROS 2 firmware interface

[Architecture](../../docs/architecture.md) · [Hardware setup](../../docs/installation.md) · [V1 serial bridge](../../../native/README.md)

`mower_comms` uses one xbot connection context for the V1 bridge or V2 board.
The process runs ROS nodes for board identity, emergency, drive, blade, power, inertial measurements and panel.
It adds GPS, battery management (BMS) and input services when configured.

## ROS interfaces

| Name | Data flow |
| --- | --- |
| [`/hardware/status`](../openmower_interfaces/msg/HardwareStatus.msg) | The client reports session, drive readiness, emergency state and blade feedback. |
| [`/hardware/command`](../openmower_interfaces/msg/ActuatorCommand.msg) | The mission sends time-limited drive and blade permissions. |
| `/hardware/acknowledge` | The mission requests emergency acknowledgement for the active session. |
| `/hardware/imu`, `/hardware/twist` | The client supplies inertial measurements and wheel motion to localization. |
| `/hardware/fix`, `/hardware/gnss_local` | The receiver supplies absolute or local positions. |
| `/hardware/gga`, `/hardware/rtcm` | The NTRIP client receives the rover position and returns corrections as byte arrays. |
| `/hardware/battery`, [`/hardware/telemetry`](../openmower_interfaces/msg/HardwareTelemetry.msg) | Battery, motor controller (ESC), charger and BMS measurements. Check validity flags and NaN values for missing data. |
| `/mission/command`, `/hardware/panel_result` | The panel requests a [mission command](../openmower_mission/README.md). The client reports its result. |

## Motion and feedback

`commissioned` and `enable_blade` default to `false`.
The [command receiver](src/authority.cpp) checks the active session, increasing sequence and timestamp.
Permits expire 250 ms after issue on a steady clock.
The xbot reader checks the claim, sender sequence and sample age before accepting feedback.

Emergency acknowledgement requires fresh firmware data that shows the cause has cleared.
The client saves the latch change before accepting a new permit.
It discards permits from before acknowledgement. Give a separate motion command.

### Blade feedback

The client matches the request ID to the direction hold, actual nonzero output and measured RPM.
The mission starts the spin-up timer when the client sends power. A later RPM sample must confirm spin-up.

For reversible blades, the client must verify rest after startup, reconnect and before each direction change.
A zero-duty packet alone cannot confirm a stop.
The client needs an RPM sample after the neutral request and the applicable delay.
Measure the delay from the latest possible power command or the new hardware session.

| Firmware | Minimum delay | Basis |
| --- | ---: | --- |
| Native V1 bridge | 1.5 s | 1.2 s power hold plus 0.3 s RPM delay |
| V2 releases below and pinned `1193063` | 14 s | 13 s power hold including watchdog and link margin, plus 1 s RPM delay |

Unknown timing blocks blade power with `HARDWARE_BLADE_TIMING_UNVERIFIED`.
`StartNavigationTest` remains available when the drive checks pass.

At `motor_hot_temperature` the controller blocks blade use until a fresh reading reaches `motor_cold_temperature` or lower.
With `motor_temperature_required`, a missing reading also blocks blade use.

## V2 compatibility

The [released firmware fixtures](test/released_v2/schemas/README.md) cover `v1.4.0` through `v1.4.3` and `v1.5.0`.
These releases report major compatibility 1 with Meta v1, DiffDrive v1 and Mower v2.
They have no variant query.

| Board | Configuration |
| --- | --- |
| Yard Force | For stage-two configuration, match `firmware.board` to `YardForce` or `YardForce-V4`. The YFR4 reports circuit board temperature only. |
| Sabo | The carrier EEPROM selects the robot. Set `hardware.model: Sabo` on the host. |
| `xBot` | This board lacks the required Mower service. Motion stays disabled. |

Known V2 firmware sends half the right-minus-left wheel speed.
The calibrated adapter divides the full difference by the wheel track to report yaw in rad/s.
If firmware or calibration is unknown, it reports NaN for yaw and keeps available linear data.
V1 already reports yaw in rad/s.

## V2 input layouts

Check each [stock layout](../openmower_bringup/config/inputs) against the board before selecting `hardware.input_profile`.
For `nodes.mower_comms.input_config_file`, use a JSON object with one ordered array per driver.
Supply 1 to 64 inputs. Driver and input order determine event indices.
Firmware receives the driver fields and emergency definitions. The host keeps `name` and `actions`.

Action keys combine context and gesture. For example, `idle/short` can request `StartMowing`,
`mowing/short` can request `Pause` and `paused/short` can request `Resume`.
A long press can request `AcknowledgeEmergency` after the cause clears.
Verify every stop and lift input during bench tests with the actuators disabled.

## Positioning

Select `UBX` or `NMEA` with `firmware.services.gps.protocol`.
Localization checks fix quality, measured accuracy and age.
A stationary receiver can send the same coordinates on each new measurement.
Older V2 NMEA firmware can repeat an old fix after signal loss. The host cannot detect the difference.
Check [firmware issue 96](https://github.com/xtech/fw-openmower-v2/issues/96) before qualification.

For local XY coordinates, set `datum_lat` and `datum_long` under `firmware.services.gps`.
The client converts grid offsets into geographic coordinates for live NTRIP GGA.
If a V2 peer supplies absolute yaw, the host publishes it in the map grid with the matching fix timestamp.
The pinned firmware sends only position and velocity. [Localization](../../docs/installation.md#position-and-heading) determines heading separately.

A caster can instead use a surveyed location.
Set `nodes.ntrip.use_fixed_gga_position: true` and supply `fixed_latitude_deg`, `fixed_longitude_deg` and `fixed_altitude_m`.
Set `send_initial_gga` or `gga_send_interval_sec` as required. Fixed coordinates apply only to the correction server.

## Power and charging

- **Voltage.** V1 and V2 use the board's analogue inputs first. V2 can also use recent smart-pack battery frames (within five seconds), then charger data.
  Charger communication loss invalidates the charger's stored voltage, current and charge state. Independent readings remain eligible.
- **Return to dock.** Critical voltage requests an immediate return. The ordinary empty condition uses the maximum voltage over 20 seconds to ignore brief drops.
- **V2 settings.** Under `firmware.services.power`, `system_current` limits the wall supply in amperes. Hardware limits still apply.
  `charge_re_charge_voltage` values 0, 1, 2 and 3 select 93.0%, 94.3%, 95.2% and 97.6%. Use `-1` for the firmware default.
- **Battery identity.** BMS v1 can repeat retained readings after a failed read. The host requires independent data.
  BMS v2 adds live readings, cell voltages and pack identity. Diagnostics include cycle count, status bits and the raw register when available.
  `/hardware/bms_identity` clears when voltage expires or after five seconds without an identity reply.
  A new pack needs a voltage sample and a confirming reply.

`/hardware/telemetry` uses reliable, transient-local delivery. The identity topic also retains its latest sample.
