#include <BmsServiceBase.hpp>
#include <DiffDriveServiceBase.hpp>
#include <EmergencyServiceBase.hpp>
#include <HighLevelServiceBase.hpp>
#include <ImuServiceBase.hpp>
#include <MetaServiceBase.hpp>
#include <MowerServiceBase.hpp>
#include <PowerServiceBase.hpp>
#include <service_ids.h>
#include <xbot-service/Io.hpp>
#include <xbot-service/portable/system.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string_view>
#include <syncstream>
#include <thread>

namespace {
using namespace xbot::service;
using xbot::datatypes::RpcStatus;
namespace ids = xbot::service_ids;

/// Released MotorDriver byte for a healthy idle controller.
constexpr uint8_t esc_ok = 200;
/// Released MotorDriver byte for a running controller.
constexpr uint8_t esc_running = 201;
/// Unrecognized status byte used to test rejection of malformed feedback.
constexpr uint8_t esc_malformed = 204;

class Meta final : public MetaServiceBase {
 public:
  /// Configure the fixture's firmware string and optional major-version RPC.
  Meta(std::string_view firmware, bool major_supported)
      : MetaServiceBase(ids::META), firmware_(firmware), major_supported_(major_supported) {}

  /// Check that the client has committed the expected robot variant.
  bool has_configured_variant(std::string_view expected) const {
    if (!__atomic_load_n(&RobotFirmware.valid, __ATOMIC_ACQUIRE)) return false;
    return std::string_view(RobotFirmware.value, RobotFirmware.length) == expected;
  }

 private:
  /// Return the firmware tag selected by the wire test.
  void RPCGetFirmwareVersion(uint16_t id, char*, uint16_t*) override {
    SendRpcResponse(id, RpcStatus::SUCCESS, firmware_.data(), firmware_.size());
  }
  /// Answer supported major-version requests and simulate a timeout otherwise.
  void RPCGetMajorVersion(uint16_t id) override {
    if (!major_supported_) return;
    constexpr uint16_t major = 1;
    SendRpcResponse(id, RpcStatus::SUCCESS, &major, sizeof(major));
  }
  std::string_view firmware_;
  bool major_supported_;
};

class Emergency final : public EmergencyServiceBase {
 public:
  /// Register the fixture's emergency reason service.
  Emergency() : EmergencyServiceBase(ids::EMERGENCY) {}

 private:
  /// Update the simulated reason mask from a complete add and clear pair.
  void OnHighLevelEmergencyChanged(const uint16_t* values, uint32_t length) override {
    if (length == 2) reasons_.store(static_cast<uint16_t>((reasons_.load() | values[0]) & ~values[1]));
  }
  /// Publish the current emergency bits on the scheduled heartbeat.
  void tick() { SendEmergencyReason(reasons_.load()); }
  std::atomic<uint16_t> reasons_{};
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000,
                            XBOT_FUNCTION_FOR_METHOD(Emergency, &Emergency::tick, this)};
};

class Drive final : public DiffDriveServiceBase {
 public:
  /// Monitor fixture files that request malformed status or externally induced motion.
  Drive(const std::filesystem::path& malformed, const std::filesystem::path& pushed)
      : DiffDriveServiceBase(ids::DIFF_DRIVE), malformed_(malformed), pushed_(pushed) {}

 private:
  /// Remember planar demand and signal the first nonzero command to the test harness.
  void OnControlTwistChanged(const double* values, uint32_t length) override {
    if (length != 6) return;
    linear_.store(values[0]);
    angular_.store(values[5]);
    if ((values[0] != 0.0 || values[5] != 0.0) && !commanded_.exchange(true)) {
      std::osyncstream(std::cout) << "Nonzero drive command" << std::endl;
    }
  }
  /// Emulate signed wheel feedback and configurable ESC status in one drive transaction.
  void tick() {
    const bool malformed = std::filesystem::exists(malformed_);
    double velocity[]{linear_.load(), 0, 0, 0, 0, 0};
    const auto turn = std::filesystem::exists(pushed_) ? 1.0 : angular_.load();
    if (turn != 0.0) {
      // Released boards count forward tacho in opposite directions on each side.
      // A 0.1 s interval at 1000 ticks/m gives 0.1 and 0.3 m/s wheel speeds.
      const auto left_ticks = turn > 0.0 ? 10 : 30;
      const auto right_ticks = turn > 0.0 ? -30 : -10;
      velocity[0] = (left_ticks - right_ticks) / 200.0;
      velocity[5] = -(left_ticks + right_ticks) / 200.0;
    }
    const uint32_t ticks[]{10123, 10456};
    StartTransaction();
    SendActualTwist(velocity, 6);
    SendLeftESCStatus(malformed ? esc_malformed : esc_ok);
    SendRightESCStatus(esc_running);
    SendLeftESCTemperature(33.25F);
    SendRightESCTemperature(34.5F);
    SendLeftESCCurrent(1.75F);
    SendRightESCCurrent(2.25F);
    SendWheelTicks(ticks, 2);
    CommitTransaction();
  }
  const std::filesystem::path& malformed_;
  const std::filesystem::path& pushed_;
  std::atomic<double> linear_{}, angular_{};
  std::atomic<bool> commanded_{};
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000,
                            XBOT_FUNCTION_FOR_METHOD(Drive, &Drive::tick, this)};
};

class Mower final : public MowerServiceBase {
 public:
  /// Configure independent malformed-status and missing-RPM test controls.
  Mower(const std::filesystem::path& malformed, const std::filesystem::path& rpm_missing)
      : MowerServiceBase(ids::MOWER), malformed_(malformed), rpm_missing_(rpm_missing) {}

 private:
  /// Record the requested duty and log changes for the harness.
  void OnMowerSpeedChanged(const float& value) override {
    const auto previous = duty_.exchange(value);
    if (value != previous) std::osyncstream(std::cout) << "Mower duty " << value << std::endl;
  }
  /// Publish duty-dependent blade feedback with optional status and RPM faults.
  void tick() {
    const bool malformed = std::filesystem::exists(malformed_);
    const auto duty = duty_.load();
    StartTransaction();
    SendMowerStatus(malformed ? esc_malformed : duty == 0 ? esc_ok : esc_running);
    SendMowerRunning(duty != 0);
    if (!std::filesystem::exists(rpm_missing_)) SendMowerMotorRPM(std::abs(duty * 6000.0F));
    SendMowerMotorCurrent(1.5F);
    SendMowerMotorTemperature(0.F);  // Released YFR4 sends a default zero without a motor-temperature sensor.
    SendMowerESCTemperature(39.F);
    CommitTransaction();
  }
  const std::filesystem::path& malformed_;
  const std::filesystem::path& rpm_missing_;
  std::atomic<float> duty_{};
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000,
                            XBOT_FUNCTION_FOR_METHOD(Mower, &Mower::tick, this)};
};

class Power final : public PowerServiceBase {
 public:
  /// Attach the fixture's missing-voltage switch to the power service.
  explicit Power(const std::filesystem::path& voltage_missing)
      : PowerServiceBase(ids::POWER), voltage_missing_(voltage_missing) {}

 private:
  /// Simulate charger communication loss with a cached reading and no ADC fallback.
  void tick() {
    const bool unavailable = std::filesystem::exists(voltage_missing_);
    const std::string_view state = unavailable ? "Comms Error" : "Idle";
    StartTransaction();
    SendBatteryVoltage(27.5F);  // Retained by the charger after communications stop.
    if (!unavailable) SendBatteryVoltageADC(27.375F);
    SendChargeVoltageADC(0.F);
    SendChargingStatus(state.data(), state.size());
    SendChargerEnabled(0);
    CommitTransaction();
  }
  const std::filesystem::path& voltage_missing_;
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000,
                            XBOT_FUNCTION_FOR_METHOD(Power, &Power::tick, this)};
};

class Imu final : public ImuServiceBase {
 public:
  /// Register the stationary IMU fixture.
  Imu() : ImuServiceBase(ids::IMU) {}

 private:
  /// Send a nine-axis sample with gravity along positive Z.
  void tick() {
    const double values[]{0, 0, 9.81, 0, 0, 0, 0, 0, 0};
    SendAxes(values, 9);
  }
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000,
                            XBOT_FUNCTION_FOR_METHOD(Imu, &Imu::tick, this)};
};

class Bms final : public BmsServiceBase {
 public:
  /// Register the smart battery fixture for the selected schema.
  Bms() : BmsServiceBase(ids::BMS) {}

 private:
  /// Emit schema-specific pack fields, including ambiguous extra bytes on BMS v1.
  void tick() {
    const float cells[]{3.5F, 3.75F};
    StartTransaction();
    SendVoltage(27.25F);
    SendCurrent(-1.25F);
    SendRelativeStateOfCharge(0.625F);
    SendRemainingCapacity(2.25F);
    SendFullChargeCapacity(3.75F);
    SendCycleCount(74);
    SendTemperature(21.5F);
    SendBatteryStatus(BatteryStatusBit::STATUS_DISCHARGING);
#ifdef RELEASED_BMS_V1
    // Legal Extra Data bytes that would look like cells if decoded using the v2 field ID.
    SendExtraData(reinterpret_cast<const char*>(cells), sizeof(cells));
#else
    SendCellVoltages(cells, 2);
    SendBatteryStatusRaw(0x2504);
#endif
    CommitTransaction();
  }
#ifndef RELEASED_BMS_V1
  /// Return a fixed JSON pack identity on schemas supporting device information.
  void RPCGetDeviceInfo(uint16_t id, char*, uint16_t*) override {
    constexpr std::string_view identity = R"({"name":"wire fixture"})";
    SendRpcResponse(id, RpcStatus::SUCCESS, identity.data(), identity.size());
  }
#endif
  ManagedSchedule schedule_{scheduler_, IsRunning(), 50'000,
                            XBOT_FUNCTION_FOR_METHOD(Bms, &Bms::tick, this)};
};
}  // namespace

/// Run a released-schema peer on loopback, starting peripherals after robot configuration.
int main(int argc, char** argv) {
  if (argc != 8) return 2;
  const std::string_view firmware = argv[1];
  const std::filesystem::path malformed = argv[2];
  const std::filesystem::path voltage_missing = argv[3];
  const std::filesystem::path pushed = argv[4];
  const std::filesystem::path rpm_missing = argv[5];
  const std::string_view robot = argv[6];
  xbot::service::system::initSystem(13802);
  if (!Io::start("127.0.0.1")) return 1;

  Meta meta(firmware, std::string_view(argv[7]) == "major-1");
  meta.start();
  // Match a board that needs the commissioned robot variant before its other services start.
  while (!meta.has_configured_variant(robot)) std::this_thread::sleep_for(std::chrono::milliseconds(20));
  std::osyncstream(std::cout) << "Configured robot " << robot << std::endl;

  Emergency emergency;
  Drive drive(malformed, pushed);
  Mower mower(malformed, rpm_missing);
  Power power(voltage_missing);
  Imu imu;
  HighLevelServiceBase panel(ids::HIGH_LEVEL);
  Bms bms;
  emergency.start();
  drive.start();
  mower.start();
  power.start();
  imu.start();
  panel.start();
  bms.start();
  while (true) std::this_thread::sleep_for(std::chrono::seconds(1));
}
