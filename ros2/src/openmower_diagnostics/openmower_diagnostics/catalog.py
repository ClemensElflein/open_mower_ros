"""Version 1 operator fault catalog. Format codes are shared on the ROS and app boundary."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Fault:
    severity: str
    message: str
    capability: str
    check: str
    recovery: str


CATALOG_VERSION = 1
FAULTS = {}


def _register(codes, severity, message, capability, check, recovery):
    entry = Fault(severity, message, capability, check, recovery)
    for code in codes.split():
        FAULTS[code] = entry


_register("HARDWARE_EMERGENCY EMERGENCY_LATCH_RESTORED EMERGENCY_ACKNOWLEDGEMENT_REQUIRED "
          "EMERGENCY_CAUSE_NOT_CLEAR HARDWARE_ACKNOWLEDGEMENT_REJECTED HARDWARE_ACKNOWLEDGEMENT_TIMEOUT "
          "ACKNOWLEDGEMENT_EVIDENCE_LOST ACKNOWLEDGEMENT_UNCONFIRMED",
          "emergency", "An emergency is active or latched.", "drive and blade",
          "Keep clear. Remove the cause with the mower safely powered down, then acknowledge from the panel.",
          "Fresh feedback confirms the cause cleared and acknowledges the latch.")
_register("V1_MAINBOARD_STALE", "operator",
          "The bridge is running, but the mainboard has stopped replying. Drive and blade commands are blocked. "
          "Motor stop is unconfirmed.", "drive and blade",
          "Keep clear of the mower. Once it is safely powered down, check mainboard power and the serial cable.",
          "Mainboard ready appears after fresh feedback returns.")
_register("V1_MAINBOARD_PORT V1_ESC_PORT SERIAL_PORT_MISSING SERIAL_PORT_PERMISSION",
          "operator", "A configured serial port could not be opened.", "drive and blade",
          "Power down the mower. Check the configured serial device, cable and the service user's device permissions.",
          "The service opens the port and receives fresh frames.")
_register("SERIAL_FRAMES_CORRUPT", "operator", "The serial link has rejected frames.", "hardware feedback",
          "With the mower powered down, check the selected device, cable and serial settings.",
          "Valid board and ESC frames arrive without new rejection counts.")
_register("V1_ESC_FAULT V1_ESC_STALE HARDWARE_DRIVE_FEEDBACK DRIVE_NOT_READY", "operator",
          "Fresh, usable wheel motor feedback is unavailable.", "drive",
          "Keep clear. Power down the mower before checking ESC power, cables and reported controller faults.",
          "Both wheel controllers report fresh, fault-free feedback.")
_register("V1_CONFIG_READBACK_MISMATCH", "operator", "The V1 board settings did not match the bridge settings.",
          "hardware commissioning", "Compare the desired settings with the board readback while stopped.",
          "The bridge confirms the settings in a fresh readback.")
_register("V1_BRIDGE_STOPPED NATIVE_HEALTH_STALE", "operator", "The V1 bridge is stopped or its health is stale.",
          "drive and blade", "Check the local V1 bridge service and its journal while the mower is stopped.",
          "The bridge publishes fresh health observations.")
_register("XBOT_LINK_FAILED XBOT_HEARTBEAT_STALE XBOT_PEER_UNAVAILABLE", "operator",
          "The expected xbot command peer is unavailable or its claim is ambiguous.", "drive and blade",
          "Check the board and bridge, multicast connectivity and whether another peer is claiming the same services.",
          "One compatible peer supplies fresh, consistent feedback.")
_register("XBOT_FIRMWARE_PENDING", "waiting", "The mower is waiting for compatible firmware evidence.",
          "drive and blade", "Check that the configured board generation and firmware are supported.",
          "The firmware handshake succeeds.")
_register("HARDWARE_STATUS_STALE HARDWARE_STATUS_UNKNOWN HARDWARE_SESSION_CHANGED", "operator",
          "Hardware feedback is absent, stale or from a new command link.", "drive and blade",
          "Keep clear and check the mower communications service.", "Fresh status arrives for the active link.")
_register("HARDWARE_UNCOMMISSIONED", "operator", "The installation has not passed hardware commissioning.",
          "drive and blade", "Complete the hardware verification with the blade isolated.",
          "The commissioned board reports ready.")
_register("SOUND_SYNC_FAILED SOUND_SYNC_BUSY SOUND_STATUS_STALE", "operator",
          "V2 sound synchronization could not be confirmed.", "announcements",
          "Check the local sound supervisor journal, soundctl installation and FileService availability.",
          "The sound supervisor reports a completed synchronization.")
_register("SOUND_DEVICE_UNREACHABLE", "operator", "The configured V2 SoundService is unavailable.",
          "announcements", "Check the V2 sound hardware and the dedicated firmware link.",
          "The firmware advertises SoundService and the synchronization completes.")
_register("SOUND_CLIPS_UNAVAILABLE", "operator", "Some configured V2 announcements are missing or stale.",
          "announcements", "Check the local sound supervisor journal and supply matching local recordings.",
          "The required recordings are present during a completed synchronization.")
_register("SOUND_VOLUME_UNCONFIRMED", "operator", "The configured V2 master volume could not be sent.",
          "announcements", "Check the firmware link and SoundService after its definitions restart.",
          "The firmware receives the configured volume.")
_register("NTRIP_CORRECTIONS_UNAVAILABLE", "operator",
          "The correction connection is unavailable even if the GNSS receiver still reports fixes.",
          "precise position", "Check the configured NTRIP connection and mountpoint.",
          "Valid RTCM corrections stream again.")
_register("POSITION_UNAVAILABLE POSITION_NOT_READY GNSS_GATE_UNCONFIRMED", "waiting",
          "A fresh qualified mower position is unavailable.", "autonomous travel",
          "Check the GNSS receiver and correction status from a location with clear sky.",
          "Localization reports a valid position.")
_register("HEADING_UNCONFIRMED LOCALIZATION_NOT_READY UNDOCK_LOCALIZATION_TIMEOUT DOCK_RETRY_LOCALIZATION_TIMEOUT",
          "waiting", "The mower has no verified heading yet.", "autonomous travel",
          "Check GNSS reception and the approved dock alignment or heading calibration.",
          "Localization reports a valid heading.")
_register("LOCAL_ODOMETRY_STALE TRACKING_EVIDENCE_STALE TRACKING_EVIDENCE_INVALID TRACKING_FRAME_UNAVAILABLE "
          "TRACKING_CONTINUITY_LOST TRACKING_START_UNVERIFIED",
          "operator", "The mower cannot verify its motion from fresh localization evidence.", "autonomous travel",
          "Check wheel and IMU feedback and the localization status.",
          "Fresh, continuous tracking evidence is available in the map frame.")
_register("BLADE_CONFIRMATION_LOST BLADE_CONFIRMATION_UNAVAILABLE BLADE_SPINUP_TIMEOUT",
          "operator", "Measured blade motion did not confirm the requested operation.", "cutting",
          "Keep clear. Power down and isolate the blade before checking the blade controller and its feedback.",
          "The controller supplies valid measured blade feedback during an authorized blade check.")
_register("MOWER_DISABLED", "operator", "Cutting is disabled in this installation.", "cutting",
          "Check the installation's blade setting while stopped.",
          "The configured operating mode authorizes cutting.")
_register("BATTERY_LOW MOTOR_HOT CHARGE_OR_COOLING_HOLD CHARGE_OR_COOLING_RETURN",
          "waiting", "Battery or motor temperature limits are holding the mower.", "cutting",
          "Check battery charge and allow hot motors to cool.",
          "Power and temperature feedback return to operating limits.")
_register("RAIN_HOLD RAIN_RETURN", "waiting", "The mower is waiting for dry conditions.", "cutting",
          "Check weather and the rain sensor.", "The configured rain hold clears.")
_register("DOCK_CHARGING_UNCONFIRMED", "waiting", "The mower detected dock contact without confirming charging.",
          "charging", "Keep clear while checking station power and the charging contacts.",
          "The mower reports charging in addition to dock contact.")
_register("DOCK_FAILED DOCK_CONTACT_LOST NO_DOCK DOCK_RETRY UNDOCK_REVERSE_UNSUPPORTED "
          "UNDOCK_ENDPOINT_UNVERIFIED UNDOCK_POSE_UNVERIFIED",
          "operator", "Docking or undocking is incomplete.", "dock travel",
          "Check station selection, the saved dock pose, station power and the clear approach.",
          "The docking sequence confirms its target or fresh dock contact.")
_register("MAP_UNAVAILABLE MAP_INVALID MAP_REVISION_CHANGED NO_MOWING_AREA RESTART_AREA_REQUIRED",
          "operator", "The mission cannot use the saved map or safely resume its original revision.", "mowing plan",
          "Review the saved boundary, active mowing areas and map revision in the editor.",
          "A valid saved map and compatible plan are available.")
_register("RECORDING_SAVE_FAILED", "operator", "The map recording did not save.", "map editing",
          "Keep the editor or recording open. Note the saved revision below, check storage, and retry the save.",
          "The server confirms the new revision was written.")
_register("COVERAGE_PLAN_FAILED NAVIGATION_FAILED SEGMENT_START_UNVERIFIED SEGMENT_ENDPOINT_UNVERIFIED "
          "ACTION_RESULT_INVALID ACTION_SEND_FAILED ACTION_SERVER_UNAVAILABLE ACTION_TIMEOUT",
          "operator", "The mower could not plan or verify the requested route.", "autonomous travel",
          "Check route connectivity, obstacles and navigation service readiness before retrying.",
          "A verified route and current position are available.")
_register("ACTION_CANCEL_TIMEOUT ACTION_TERMINAL_UNKNOWN PREVIOUS_GOAL_NOT_IDLE STOP_MISSION_FIRST",
          "operator", "The previous command has not reached a verified stopped state.", "new mission commands",
          "Keep clear and check the active mission before trying another command.",
          "The previous operation terminates and the mower reports its new state.")
_register("STORAGE_EXHAUSTED", "operator", "Mower data storage is full or nearly full.", "recording and persistence",
          "Free space on the installation volume while preserving maps and checkpoints.",
          "The volume has free blocks and inodes and a subsequent save succeeds.")
_register("CHECKPOINT_UNAVAILABLE COMMAND_RECEIPT_UNAVAILABLE HARDWARE_EMERGENCY_STORAGE",
          "operator", "The mower could not persist safety or mission state.", "mission changes",
          "Check free space and data-directory write permissions while the mower is stopped.",
          "The next required checkpoint or safety-state write succeeds.")
_register("BROKER_UNAVAILABLE", "operator", "The app's MQTT broker is disconnected.", "app and automation",
          "Check broker power, connectivity and the configured credentials.",
          "The gateway reconnects and publishes current mower status.")
_register("GATEWAY_STATUS_STALE", "waiting", "The mower has stopped receiving status from the app gateway.",
          "app and automation", "Check that the MQTT gateway process is running and its ROS connection is healthy.",
          "The gateway reports fresh broker status.")
_register("MISSION_STATUS_STALE", "waiting", "The mission controller has supplied no recent status.", "mission commands",
          "Check the mission controller and ROS services.", "Fresh mission status is available.")
_register("MISSION_RESTARTED OPERATOR_PAUSE", "waiting", "The current mission is paused.", "automatic mowing",
          "Check the current state and choose Resume when it is safe.",
          "The mission accepts Resume and reports its next state.")
_register("STALE_STATE_REVISION REQUEST_ID_CONFLICT REQUEST_PENDING", "waiting",
          "The command does not match the current request or mower state.", "requested command",
          "Refresh mower status before submitting a fresh request.", "A command for the current state is accepted.")
_register("INVALID_COMMAND_REQUEST COMMAND_REJECTED UNKNOWN_COMMAND NOT_RECORDING NOT_RUNNING NO_ACTIVE_MOWING_JOB "
          "NO_ACTIVE_SEGMENT NO_EMERGENCY_TO_ACKNOWLEDGE",
          "operator", "The requested command is unavailable for the current mower state.", "requested command",
          "Refresh mower status and choose an available action.", "The mower accepts an available action.")
_register("COMPONENT_ERROR MISSION_INTERNAL_ERROR", "operator", "A mower component reported an unexpected fault.",
          "component availability", "Inspect the component's local journal for the diagnostic detail.",
          "The component reports healthy status again.")

WAITING_CODES = {"READY", "IDLE", "COMMAND_ACCEPTED", "ACCEPTED", "DOCK_REQUESTED", "DOCK_CONTACT", "DOCK_ALIGNED",
                 "DOCK_CHARGING_CONFIRMED", "DOCK_RETRY_LOCALIZATION_READY", "LOCALIZATION_ACQUIRED", "UNDOCKED",
                 "PREVIOUS_ACTION_IDLE", "RETURN_TO_DOCK", "RETURN_TO_DOCK_PENDING", "AT_SEGMENT_START",
                 "COVERAGE_PLAN_READY", "MOWING_AUTHORIZED", "BLADE_CONFIRMED", "SEGMENT_CUT", "TRANSFER_VERIFIED",
                 "NEXT_SEGMENT", "NEXT_AREA", "AREA_SKIPPED", "SEGMENT_SKIPPED", "JOB_AREA_RESTARTED",
                 "JOB_DISCARDED", "JOB_FINISHED_WITH_SKIPS", "JOB_VERIFIED_COMPLETE", "EMERGENCY_ACKNOWLEDGED",
                 "RECORDING_DISCARDED", "RECORDING_SAVED", "RECORDING_STARTED", "BLADE_OFF_NEXT_SEGMENT",
                 "BLADE_OFF_PLAN_READY", "BLADE_OFF_TEST_STARTED", "BLADE_OFF_TEST_FINISHED",
                 "BLADE_OFF_SEGMENT_VERIFIED"}
