# How OpenMower works

[Run the simulator](../README.md) · [Configure a mower](installation.md) · [Build and test](development.md)

The computer on the mower runs ROS 2. The board and motor controllers run firmware.
The [main launch file](../src/openmower_bringup/launch/mower.launch.py) reads the configuration and starts the [ROS packages](../src).
It uses [`simulation.yaml`](../src/openmower_bringup/config/simulation.yaml) by default. A physical installation uses `mower_params.yaml`.
The `hardware.profile` setting selects `simulation`, `v1` or `v2`.

## From the app to the board

```mermaid
flowchart TB
    App["Web app or Home Assistant"] <--> Broker["MQTT broker"]
    Broker <-->|MQTT| Gateway["ROS gateway"]
    Gateway <-->|commands and state| Mission["Mission controller"]
    Mission <-->|permits and feedback| Comms["mower_comms"]
    Comms <-->|xbot over UDP| V2["V2 board"]
    Comms <-->|xbot over UDP| V1["V1 bridge"]
    V1 <-->|serial| Devices["V1 board and motor controllers"]
    Comms <-->|xbot on loopback| Sim["Simulated V2 board"]

    classDef host fill:#e7f2ff,stroke:#42709f,color:#193747
    classDef ros fill:#dff4e7,stroke:#27815a,color:#143e31
    classDef device fill:#fff0d9,stroke:#b27029,color:#543516
    class App,Broker host
    class Gateway,Mission,Comms ros
    class V1,V2,Devices,Sim device
```

The diagram shows alternative firmware connections. Each mower uses one.

| Connection | What crosses it |
| --- | --- |
| [Gateway](../src/openmower_gateway/README.md) | The host serves the app and runs the MQTT broker. The browser uses MQTT over WebSocket. The gateway translates app requests into ROS calls and publishes state and measurements. The panel and ROS clients work without MQTT. |
| [V2 board](../src/mower_comms/README.md) | `mower_comms` connects directly to the board. The board controls the wheel and blade motors. It reports sensor readings, stop inputs, panel events and battery data. |
| [V1 bridge](../../native/README.md) | A separate Linux process provides xbot services. It exchanges serial packets with the mainboard and electronic speed controllers (ESCs). It also reads an optional positioning receiver over serial or TCP. |
| [Simulator](../src/openmower_simulation/launch/plant.launch.py) | The default V2 emulator provides xbot services. V1 simulation runs the real bridge against virtual serial devices. Both can use the fast model or Gazebo. |

The computer uses **xbot** for firmware services. It discovers services by multicast and selects the configured IPv4 peer.
ROS nodes exchange messages through the **Data Distribution Service (DDS)**.

## Inside ROS 2

A **topic** carries a stream of messages. A **service** returns one reply to a request.
An **action** runs a longer task, reports progress and accepts cancellation.
See the [message, service and action definitions](../src/openmower_interfaces).

```mermaid
flowchart TB
    Inputs["Panel, gateway or ROS client"] -->|mission/command| M["Mission"]
    M <-->|coverage/plan| C["Coverage planner"]
    Map["Map server"] -->|polygons| C
    Map -->|occupancy grid| N["Nav2"]
    M -->|navigation goals| N
    N -->|cmd_vel| M
    T["Manual input selector"] -->|selected velocity| M
    M -->|hardware/command| H["mower_comms"]
    H -->|hardware/status| M
    H -->|wheel, IMU and GNSS data| L["Localization"]
    L -->|pose and status| M
    L -->|odometry and transforms| N

    classDef control fill:#dff4e7,stroke:#27815a,color:#143e31
    classDef input fill:#e7f2ff,stroke:#42709f,color:#193747
    classDef motion fill:#fff0d9,stroke:#b27029,color:#543516
    class Inputs,T,Map input
    class M,C,N control
    class H,L motion
```

### Follow one mowing job

1. **Request a job.** The panel, gateway or ROS client calls [`/mission/command`](../src/openmower_interfaces/srv/MissionCommand.srv) with `StartMowing`.
   The [mission controller](../src/openmower_mission/README.md) checks readiness and saves the job.
2. **Leave the dock.** The mower uses local odometry with the blade off.
   The [localization node](../src/openmower_localization/src/reference_node.cpp) combines wheel speed, inertial sensor data (IMU) and satellite positioning (GNSS).
   It publishes `/localization/pose`, `/localization/status`, `/odom` and the transforms `map → odom → base_link`.
3. **Plan the cut.** The [map server](../src/openmower_map/openmower_map/node.py) loads `map.json`.
   The [coverage server](../src/openmower_coverage/openmower_coverage/node.py) requests paths from Slic3r by default.
   It checks the paths, clearance and map revision before returning the plan.
4. **Follow the plan.** [Nav2](../src/openmower_navigation/README.md) uses `/navigate_to_pose` for transit and `/follow_path` for each segment.
   The mission controller checks the requested velocity, position and hardware status.
   Only this controller publishes [drive and blade permits](../src/openmower_interfaces/msg/ActuatorCommand.msg) on `/hardware/command`.
5. **Verify progress.** `mower_comms` checks the hardware session and expires permits after 250 ms.
   The mission controller records a cut only when the measured pose and blade speed confirm it.
   It saves progress in `mission.checkpoint`.
6. **Return to charge.** Nav2 plans the route to the approach point.
   The mower completes the direct approach with the blade off. It checks dock contact and charging separately.

> [!WARNING]
> Direct dock exit and final approach ignore map boundaries and mapped obstacles.
> Keep both paths clear. The full mower must fit on mapped ground at the approach point.

### Other connections

| Source | Destination and purpose |
| --- | --- |
| [USB gamepad or remote joystick](../src/openmower_teleop/README.md) | The selector accepts `/teleop/joy` or `/cmd_vel_manual`. It sends one source to the mission on `/teleop/selected_cmd_vel`. |
| [Perimeter wire receiver](../src/openmower_perimeter/README.md) | The optional wire controller reads `/mower/perimeter` and requests velocity on `/perimeter/cmd_vel`. |
| [NTRIP caster](installation.md#position-and-heading) | A remote server sends GNSS corrections. The [NTRIP client](../src/openmower_ntrip/src/node.cpp) passes them to `mower_comms` on `/hardware/rtcm`. It can send the receiver position from `/hardware/gga` to the server. |
| [Diagnostics](../src/openmower_diagnostics/README.md) | Hardware, localization, gateway and mission observations feed `/diagnostics/operator` and a local status file. Optional project telemetry is off by default. |

## Inspect the running system

Start [interactive simulation](../README.md#control-the-simulator). In a second terminal, [load Pixi and the ROS setup file](../README.md#load-the-ros-commands).
These commands read the graph without changing mower state.

```sh
ros2 node list
ros2 service type /mission/command
ros2 action list -t
ros2 topic info /hardware/command --verbose
ros2 topic echo --once --qos-durability transient_local /mission/state
```

Compare [mission state](../src/openmower_interfaces/msg/MissionState.msg) with [hardware feedback](../src/openmower_interfaces/msg/HardwareStatus.msg).
A command reply tells you if the controller accepted the request. The state and feedback tell you what happened.

## Find the code

Each directory in [`ros2/src`](../src) is a ROS package.

| Question | Start here |
| --- | --- |
| Which nodes start, and with which settings? | [Launch file](../src/openmower_bringup/launch/mower.launch.py) and [runtime parameters](../src/openmower_bringup/openmower_bringup/runtime.py) |
| What happens after a command? | [Mission service](../src/openmower_mission/src/node.cpp), [state chart](../src/openmower_mission/graph/mission_v1.xml) and [action execution](../src/openmower_mission/src/execution.cpp) |
| How does a command reach the board? | [Permit checks](../src/mower_comms/src/authority.cpp), [firmware channels](../src/mower_comms/src/channels.cpp) and [V1 bridge](../../native/src/bridge.cpp) |
| How does the demo check the drive? | [Recorded garden test](../src/openmower_simulation/test/real_map_mission.py), [clearance checks](../src/openmower_simulation/test/swept_footprint.py) and [report](../src/openmower_simulation/test/report_mission.py) |
