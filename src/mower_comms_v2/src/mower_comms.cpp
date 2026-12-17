//
// Created by Clemens Elflein on 15.03.22.
// Copyright (c) 2022 Clemens Elflein and OpenMower contributors. All rights reserved.
//
// This file is part of OpenMower.
//
// OpenMower is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
// License as published by the Free Software Foundation, version 3 of the License.
//
// OpenMower is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied
// warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License along with OpenMower. If not, see
// <https://www.gnu.org/licenses/>.
//
#include <geometry_msgs/TwistStamped.h>
#include <mower_msgs/ESCStatus.h>
#include <mower_msgs/Emergency.h>
#include <mower_msgs/EmergencyStopSrv.h>
#include <mower_msgs/HighLevelControlSrv.h>
#include <mower_msgs/MowerControlSrv.h>
#include <nmea_msgs/Sentence.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <ros/spinner.h>
#include <rtcm_msgs/Message.h>
#include <sensor_msgs/Imu.h>
#include <spdlog/sinks/callback_sink.h>
#include <spdlog/spdlog.h>
#include <std_msgs/String.h>

#include <algorithm>
#include <atomic>
#include <vector>
#include <xbot/config.hpp>
#include <xbot/datatypes/XbotHeader.hpp>

#include "../../../services/service_ids.h"
#include "BmsServiceInterface.h"
#include "DiffDriveServiceInterface.h"
#include "EmergencyServiceInterface.h"
#include "GpsServiceInterface.h"
#include "HighLevelServiceInterface.h"
#include "ImuServiceInterface.h"
#include "InputServiceInterface.h"
#include "MetaServiceInterface.h"
#include "MowerServiceInterface.h"
#include "PowerServiceInterface.h"
#include "SoundSync.h"

ros::Publisher status_pub;
ros::Publisher nmea_pub;
ros::Publisher power_pub;
ros::Publisher bms_pub;
ros::Publisher bms_info_pub;
ros::Publisher gps_position_pub;
ros::Publisher status_left_esc_pub;
ros::Publisher status_right_esc_pub;
ros::Publisher emergency_pub;
ros::Publisher actual_twist_pub;
ros::Publisher action_pub;

ros::Publisher sensor_imu_pub;

ros::ServiceClient highLevelClient;

std::unique_ptr<EmergencyServiceInterface> emergency_service = nullptr;
std::unique_ptr<DiffDriveServiceInterface> diff_drive_service = nullptr;
std::unique_ptr<MowerServiceInterface> mower_service = nullptr;
std::unique_ptr<ImuServiceInterface> imu_service = nullptr;
std::unique_ptr<PowerServiceInterface> power_service = nullptr;
std::unique_ptr<BmsServiceInterface> bms_service = nullptr;
std::unique_ptr<GpsServiceInterface> gps_service = nullptr;
std::unique_ptr<InputServiceInterface> input_service = nullptr;
std::unique_ptr<HighLevelServiceInterface> high_level_service = nullptr;
std::unique_ptr<MetaServiceInterface> meta_service = nullptr;

// Motion and mower is gated off until the firmware major version has been confirmed compatible (== 1).
// Set by OnFirmwareInfoChanged().
std::atomic<bool> is_firmware_compatible{false};

xbot::serviceif::Context ctx{};

bool setEmergencyStop(mower_msgs::EmergencyStopSrvRequest& req, mower_msgs::EmergencyStopSrvResponse& res) {
  emergency_service->SetHighLevelEmergency(req.reason);
  return true;
}

void velReceived(const geometry_msgs::Twist::ConstPtr& msg) {
  if (!is_firmware_compatible.load()) {
    return;
  }
  diff_drive_service->SendTwist(msg);
}

// One xbot packet carries max_packet_size - XbotHeader bytes of payload. A larger DATA packet is
// refused by the service interface and the RTCM corrections are lost.
static constexpr size_t kMaxRtcmBatch = xbot::config::max_packet_size - sizeof(xbot::datatypes::XbotHeader);

static void sendRtcmBatch(std::vector<uint8_t>& buffer) {
  // An RTCM3 frame is at most 1029 bytes and never exceeds the batch limit, so the loop is only a
  // safety net for a larger message on the topic.
  for (size_t offset = 0; offset < buffer.size(); offset += kMaxRtcmBatch) {
    const size_t size = std::min(kMaxRtcmBatch, buffer.size() - offset);
    if (!gps_service->SendRTCM(buffer.data() + offset, static_cast<uint32_t>(size))) {
      ROS_WARN_STREAM("RTCM batch of " << size << " bytes was not sent, correcting data is lost");
    }
  }
  buffer.clear();
}

void rtcmReceived(const rtcm_msgs::Message& msg) {
  static std::vector<uint8_t> rtcm_buffer{};
  static ros::Time last_time_sent{0};
  ros::Time now = ros::Time::now();
  // Flush before appending when the next frame would not fit into one packet: the check below only
  // flushes once 1000 bytes are collected and would let the batch that crosses it grow past the
  // packet limit.
  if (!rtcm_buffer.empty() && rtcm_buffer.size() + msg.message.size() > kMaxRtcmBatch) {
    last_time_sent = now;
    sendRtcmBatch(rtcm_buffer);
  }
  // Append the bytes to the buffer
  rtcm_buffer.insert(rtcm_buffer.end(), msg.message.begin(), msg.message.end());
  // In order to not spam after each received byte, limit packets to 5Hz and to max 1k of size
  if (rtcm_buffer.size() < 1000 && (now - last_time_sent).toSec() < 0.2) return;
  last_time_sent = now;
  sendRtcmBatch(rtcm_buffer);
}

void sendEmergencyHeartbeatTimerTask(const ros::TimerEvent&) {
  emergency_service->Heartbeat();
}

void actionReceived(const std_msgs::String::ConstPtr& action) {
  input_service->OnAction(action->data);
}

void sendMowerEnabledTimerTask(const ros::TimerEvent& e) {
  mower_service->Tick();
}

void pollBmsInfoTimerTask(const ros::TimerEvent&) {
  if (bms_service) bms_service->PollDeviceInfo();
}

bool setMowEnabled(mower_msgs::MowerControlSrvRequest& req, mower_msgs::MowerControlSrvResponse& res) {
  // enable + direction -> signed speed: +1 forward, -1 reverse, 0 off.
  float speed = req.mow_enabled ? (req.mow_direction ? 1.0f : -1.0f) : 0.0f;
  if (!is_firmware_compatible.load()) {
    // Firmware not confirmed compatible: refuse to enable the mower motor.
    speed = 0.0f;
  }
  mower_service->SetMowerSpeed(speed);
  return true;
}

void OnFirmwareInfoChanged(const FirmwareInfo& info) {
  const bool compatible = (info.major == 1);
  const bool was_compatible = is_firmware_compatible.exchange(compatible);

  // A compatible firmware means the robot finished booting (Stage 2 done, or a Stage-1 board like Sabo/xBot).
  if (compatible) {
    // Only act/log on the transition.
    if (!was_compatible) {
      ROS_INFO_STREAM("Firmware compatible (version " << info.version << "). Motors enabled.");
      if (emergency_service) emergency_service->SetFirmwareIncompatibleEmergency(false);

      // SoundService does not start before it received the sound definitions.
      // Called again on every reconnect, which is idempotent (the CLI skips up-to-date files).
      sound_sync::Trigger();
    }

    // The variant is only served once the firmware finished its detection (BUSY before that), so
    // keep polling it and stop the check when it arrived.
    if (!info.variant.empty()) {
      ROS_INFO_STREAM("Low level board variant: " << info.variant);
      if (meta_service) meta_service->StopFirmwareCheck();
    }
    return;
  }

  // Firmware not compatible: latch the emergency reason (idempotent)
  // so mower_logic and the UI know why motion is blocked.
  if (emergency_service) emergency_service->SetFirmwareIncompatibleEmergency(true);

  // Not compatible: keep polling and keep logging so the state can't be missed.
  if (!info.connected) {
    ROS_WARN_STREAM(
        "Firmware version unknown: MetaService not connected. If this persists, the firmware is "
        "likely outdated. Please do an `openmower update-firmware`. Motors disabled.");
  } else if (info.major == 0) {
    ROS_WARN_STREAM("Waiting for firmware major version. Motors disabled.");
  } else {
    ROS_WARN_STREAM("Firmware major version " << info.major << " is incompatible (expected 1). Motors disabled.");
  }
}

static void spdlog_cb(const spdlog::details::log_msg& msg) {
  ros::console::Level level = ros::console::Level::Info;
  switch (msg.level) {
    case spdlog::level::level_enum::trace:
    case spdlog::level::level_enum::debug: level = ros::console::Level::Debug; break;
    case spdlog::level::level_enum::info: break;
    case spdlog::level::level_enum::warn: level = ros::console::Level::Warn; break;
    case spdlog::level::level_enum::err: level = ros::console::Level::Error; break;
    case spdlog::level::level_enum::critical: level = ros::console::Level::Fatal; break;
    case spdlog::level::level_enum::off: return;
  }
  ROS_LOG(level, ROSCONSOLE_DEFAULT_NAME, "%.*s", static_cast<int>(msg.payload.size()), msg.payload.data());
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "mower_comms_v2");

  {
    auto sink = std::make_shared<spdlog::sinks::callback_sink_mt>(spdlog_cb);
    auto logger = std::make_shared<spdlog::logger>("", std::move(sink));
    spdlog::set_default_logger(logger);
  }

  ros::NodeHandle n;
  ros::NodeHandle paramNh("/ll");

  highLevelClient = n.serviceClient<mower_msgs::HighLevelControlSrv>("mower_service/high_level_control");
  action_pub = n.advertise<std_msgs::String>("xbot/action", 1);

  std::string bind_ip = "0.0.0.0";
  paramNh.getParam("bind_ip", bind_ip);
  ROS_INFO_STREAM("Bind IP (Robot Internal): " << bind_ip);

  // Sound definitions are pushed to the low level by `soundctl sync` (see SoundSync.h).
  sound_sync::Init(paramNh);
  xbot::serviceif::SetShutdownCallback([] { ros::requestShutdown(); });
  ctx = xbot::serviceif::Start(true, bind_ip);

  // Start MetaService as early as possible, so the FW can exit its Stage-2 wait loop
  // Reads ll/board param; pushes it as RobotFirmware on every connect
  {
    meta_service =
        std::make_unique<MetaServiceInterface>(xbot::service_ids::META, ctx, n, paramNh, OnFirmwareInfoChanged);
    meta_service->Start();
  }

  // Emergency service
  emergency_pub = n.advertise<mower_msgs::Emergency>("ll/emergency", 1);
  emergency_service = std::make_unique<EmergencyServiceInterface>(xbot::service_ids::EMERGENCY, ctx, emergency_pub);
  emergency_service->Start();

  // Diff drive service
  actual_twist_pub = n.advertise<geometry_msgs::TwistStamped>("ll/diff_drive/measured_twist", 1);
  status_left_esc_pub = n.advertise<mower_msgs::ESCStatus>("ll/diff_drive/left_esc_status", 1);
  status_right_esc_pub = n.advertise<mower_msgs::ESCStatus>("ll/diff_drive/right_esc_status", 1);
  diff_drive_service = std::make_unique<DiffDriveServiceInterface>(xbot::service_ids::DIFF_DRIVE, ctx, actual_twist_pub,
                                                                   status_left_esc_pub, status_right_esc_pub, paramNh);
  if (int err = diff_drive_service->GetParamError()) return err;
  diff_drive_service->Start();

  // Mower service
  status_pub = n.advertise<mower_msgs::Status>("ll/mower_status", 1);
  mower_service = std::make_unique<MowerServiceInterface>(xbot::service_ids::MOWER, ctx, status_pub);
  mower_service->Start();

  // IMU service
  sensor_imu_pub = n.advertise<sensor_msgs::Imu>("ll/imu/data_raw", 1);
  imu_service = std::make_unique<ImuServiceInterface>(xbot::service_ids::IMU, ctx, sensor_imu_pub, paramNh);
  imu_service->Start();

  // Power service
  power_pub = n.advertise<mower_msgs::Power>("ll/power", 1);
  power_service = std::make_unique<PowerServiceInterface>(xbot::service_ids::POWER, ctx, power_pub, paramNh);
  if (int err = power_service->GetParamError()) return err;
  power_service->Start();

  // BMS service
  bms_pub = n.advertise<mower_msgs::Bms>("ll/bms", 1);
  // Latched: the device info is static for one pack, a late subscriber still gets it.
  bms_info_pub = n.advertise<mower_msgs::BmsInfo>("ll/bms/info", 1, true);
  bms_service = std::make_unique<BmsServiceInterface>(xbot::service_ids::BMS, ctx, bms_pub, bms_info_pub);
  bms_service->Start();

  // GPS service
  gps_position_pub = n.advertise<xbot_msgs::AbsolutePose>("ll/position/gps", 1);
  nmea_pub = n.advertise<nmea_msgs::Sentence>("ll/position/gps/nmea", 1);
  gps_service = std::make_unique<GpsServiceInterface>(xbot::service_ids::GPS, ctx, gps_position_pub, nmea_pub, paramNh);
  if (int err = gps_service->GetParamError()) return err;
  gps_service->Start();

  // Input service
  input_service = std::make_unique<InputServiceInterface>(xbot::service_ids::INPUT, ctx, paramNh, action_pub);
  input_service->Start();

  // HighLevel service
  high_level_service = std::make_unique<HighLevelServiceInterface>(xbot::service_ids::HIGH_LEVEL, ctx);
  high_level_service->Start();

  // All subscriptions, timers and service servers are registered after all service interfaces are
  // fully constructed, so callbacks can never fire on null pointers.
  ros::ServiceServer mow_service = n.advertiseService("ll/_service/mow_enabled", setMowEnabled);
  ros::ServiceServer ros_emergency_service = n.advertiseService("ll/_service/emergency", setEmergencyStop);
  ros::Subscriber cmd_vel_sub = n.subscribe("ll/cmd_vel", 0, velReceived, ros::TransportHints().tcpNoDelay(true));
  ros::Subscriber rtcm_sub = n.subscribe("ll/position/gps/rtcm", 0, rtcmReceived);
  // ros::Subscriber high_level_status_sub = n.subscribe("/mower_logic/current_state", 0, highLevelStatusReceived);
  ros::Timer publish_timer = n.createTimer(ros::Duration(0.5), sendEmergencyHeartbeatTimerTask);
  ros::Timer publish_timer_2 = n.createTimer(ros::Duration(5.0), sendMowerEnabledTimerTask);
  // The device info poll blocks while it waits for the pack (up to one second), so it must not
  // share the callback queue with cmd_vel and the emergency heartbeat: a dedicated queue and
  // spinner keep the control callbacks dispatchable while the poll waits.
  ros::CallbackQueue bms_info_queue;
  ros::TimerOptions bms_info_options(ros::Duration(1.0), pollBmsInfoTimerTask, &bms_info_queue);
  ros::Timer bms_info_timer = n.createTimer(bms_info_options);
  ros::AsyncSpinner bms_info_spinner(1, &bms_info_queue);
  bms_info_spinner.start();
  ros::Subscriber action_sub = n.subscribe("xbot/action", 0, actionReceived, ros::TransportHints().tcpNoDelay(true));

  ROS_INFO("All mower_comms_v2 services started");

  ros::spin();
  xbot::serviceif::Stop();

  return 0;
}
