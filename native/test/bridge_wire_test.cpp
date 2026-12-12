#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <mutex>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include <xbot-service-interface/XbotServiceInterface.hpp>
#include <xbot/datatypes/ClaimPayload.hpp>

#include "DiffDriveServiceInterfaceBase.hpp"
#include "EmergencyServiceInterfaceBase.hpp"
#include "GpsServiceInterfaceBase.hpp"
#include "HighLevelServiceInterfaceBase.hpp"
#include "MetaServiceInterfaceBase.hpp"
#include "gps_fixture.hpp"
#include "MowerServiceInterfaceBase.hpp"
#include "V1EscServiceInterfaceBase.hpp"
#include "v1_esc_service.hpp"
#include "ll_datatypes.h"
#include "serial.hpp"
#include "service_ids.h"
#include "xesc_2040_driver/xesc_2040_datatypes.h"
#include "xesc_yfr4_driver/xesc_yfr4_datatypes.h"

namespace {
using namespace openmower::v1;
using namespace std::chrono_literals;
using namespace xbot;

/// Throw with the failing wire expectation to unwind the test fixture.
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

class Tty {
 public:
  /// Open a pseudoterminal pair with a nonblocking master for the simulated device.
  Tty() {
    char path[128]{};
    if (::openpty(&master_, &slave_, path, nullptr, nullptr) != 0) throw std::runtime_error("openpty");
    name = path;
    ::fcntl(master_, F_SETFL, O_NONBLOCK);
    ::fcntl(master_, F_SETFD, FD_CLOEXEC);
    ::fcntl(slave_, F_SETFD, FD_CLOEXEC);
  }
  /// Release both ends of the emulated UART.
  ~Tty() { ::close(master_); ::close(slave_); }
  /// Inject a complete device transmission into the bridge.
  void send(Bytes bytes) { require(::write(master_, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size()), "fixture UART write"); }
  /// Borrow the available bridge output until the next fixture read.
  Bytes read() {
    const auto count = ::read(master_, input_.data(), input_.size());
    return count > 0 ? Bytes{input_.data(), static_cast<size_t>(count)} : Bytes{};
  }
  std::string name;
 private:
  int master_{-1}, slave_{-1};
  std::array<uint8_t, 4096> input_{};
};

struct Process {
  pid_t pid{-1};
  /// Terminate and reap the bridge child even when an assertion throws.
  ~Process() {
    if (pid > 0) { ::kill(pid, SIGTERM); ::waitpid(pid, nullptr, 0); }
  }
};

struct Fixture {
  Tty board, left, right, blade, gps;
  CobsFrames ll_frames, left_frames, right_frames, blade_frames;
  unsigned ll_beats{};
  ll_high_level_state panel_state{};
  double l{}, r{}, m{};
  uint32_t lt{}, rt{}, sequence{};
  bool board_live{true}, right_live{true};
  std::vector<uint8_t> receiver;

  /// Return the latest decoded duty, retaining the previous value across partial frames.
  static double duty(Tty& tty, CobsFrames& frames, double old) {
    for (const auto& frame : frames.consume(tty.read())) {
      if (frame[0] == XESC2040_MSG_TYPE_CONTROL && frame.size() == sizeof(Xesc2040ControlPacket)) {
        std::memcpy(&old, frame.data() + 1, sizeof(old));
      }
    }
    return old;
  }

  /// Process bridge traffic and emit one cycle of enabled board and motor feedback.
  void step() {
    for (const auto& frame : ll_frames.consume(board.read())) {
      if (frame[0] == PACKET_ID_LL_HEARTBEAT) ++ll_beats;
      if (frame[0] == PACKET_ID_LL_HIGH_LEVEL_STATE && frame.size() == sizeof(panel_state))
        std::memcpy(&panel_state, frame.data(), sizeof(panel_state));
      if (frame[0] == PACKET_ID_LL_HIGH_LEVEL_CONFIG_REQ) {
        auto bytes = frame;
        bytes[0] = PACKET_ID_LL_HIGH_LEVEL_CONFIG_RSP;
        board.send(CobsFrames::encode(Bytes(bytes).first(bytes.size() - 2)));
      }
    }
    l = duty(left, left_frames, l);
    r = duty(right, right_frames, r);
    m = duty(blade, blade_frames, m);
    const auto rtcm = gps.read();
    receiver.insert(receiver.end(), rtcm.begin(), rtcm.end());
    if (board_live) {
      ll_status status{};
      status.type = PACKET_ID_LL_STATUS;
      status.status_bitmask = LL_STATUS_BIT_INITIALIZED | LL_STATUS_BIT_RASPI_POWER;
      status.v_system = 28;
      status.batt_percentage = 80;
      board.send(encode_packet(status));
      ll_imu imu{};
      imu.type = PACKET_ID_LL_IMU;
      imu.dt_millis = 20;
      imu.acceleration_mss[2] = 9.81F;
      board.send(encode_packet(imu));
    }
    if (std::abs(l) > 0.001) lt += 2;
    if (std::abs(r) > 0.001) rt += 3;
    Xesc2040StatusPacket esc{};
    esc.message_type = XESC2040_MSG_TYPE_STATUS;
    esc.seq = ++sequence;
    esc.fw_version_major = 1;
    esc.voltage_input = 28;
    esc.temperature_pcb = 24;
    esc.temperature_motor = 26;
    esc.duty_cycle = l;
    esc.tacho_absolute = lt;
    esc.direction = l < 0;
    left.send(encode_packet(esc));
    if (right_live) {
      esc.duty_cycle = r;
      esc.tacho_absolute = rt;
      esc.direction = r < 0;
      right.send(encode_packet(esc));
    }
    XescYFR4StatusPacket cutter{};
    cutter.message_type = XESCYFR4_MSG_TYPE_STATUS;
    cutter.seq = sequence;
    cutter.fw_version_major = 1;
    cutter.temperature_pcb = 29;
    cutter.duty_cycle = m;
    cutter.rpm = std::abs(m) > 0.1 ? 2500 : 0;
    blade.send(encode_packet(cutter));
  }
};

class Meta final : public MetaServiceInterfaceBase {
 public:
  /// Connect a metadata client to the test transport.
  explicit Meta(serviceif::Context ctx) : MetaServiceInterfaceBase(service_ids::META, ctx) {}
 private:
  /// Register the bridge firmware name for the metadata handshake.
  bool OnConfigurationRequested(uint16_t) override {
    StartTransaction(true);
    SetRegisterRobotFirmware("openmower-v1-bridge", 19);
    return CommitTransaction();
  }
};

class Emergency final : public EmergencyServiceInterfaceBase {
 public:
  /// Observe emergency reasons on the fixture's client connection.
  explicit Emergency(serviceif::Context ctx) : EmergencyServiceInterfaceBase(service_ids::EMERGENCY, ctx) {}
  std::atomic<uint16_t> reason{UINT16_MAX};
  /// Renew the application heartbeat with no active high-level emergency.
  void beat() { const uint16_t data[]{0, EmergencyReason::HIGH_LEVEL}; SendHighLevelEmergency(data, 2); }
 private:
  /// Retain the latest reason mask for the test thread.
  void OnEmergencyReasonChanged(const uint16_t& value) override { reason = value; }
};

class Drive final : public DiffDriveServiceInterfaceBase {
 public:
  /// Attach the test client to differential drive commands and feedback.
  explicit Drive(serviceif::Context ctx) : DiffDriveServiceInterfaceBase(service_ids::DIFF_DRIVE, ctx) {}
  std::atomic<double> speed{}, yaw{};
  /// Send forward speed and yaw rate in a six-axis twist.
  void command(double linear, double angular) { const double data[]{linear, 0, 0, 0, 0, angular}; SendControlTwist(data, 6); }
 private:
  /// Supply the fixture's wheel spacing and encoder scale.
  bool OnConfigurationRequested(uint16_t) override {
    StartTransaction(true);
    SetRegisterWheelDistance(0.4);
    SetRegisterWheelTicksPerMeter(1000);
    return CommitTransaction();
  }
  /// Capture planar motion only from complete twist messages.
  void OnActualTwistChanged(const double* value, uint32_t length) override {
    if (length == 6) { speed = value[0]; yaw = value[5]; }
  }
};

class Mower final : public MowerServiceInterfaceBase {
 public:
  /// Connect the test client to the shared mower service.
  explicit Mower(serviceif::Context ctx) : MowerServiceInterfaceBase(service_ids::MOWER, ctx) {}
  std::atomic<float> rpm{};
 private:
  /// Record blade feedback for comparison with the simulated controller.
  void OnMowerMotorRPMChanged(const float& value) override { rpm = value; }
};

class EscTelemetry final : public V1EscServiceInterfaceBase {
 public:
  /// Subscribe to the bridge's supplemental controller telemetry.
  explicit EscTelemetry(serviceif::Context ctx) : V1EscServiceInterfaceBase(esc_service_id, ctx) {}
  std::atomic<double> left_motor_temp{NAN}, blade_rpm{NAN};
  std::atomic<bool> wheel_rpm_reported{};
  std::atomic<uint32_t> left_ticks{}, right_ticks{};

 private:
  /// Select the controller for subsequent fields in this transaction.
  void OnControllerChanged(const uint8_t& value) override { controller_ = value; }
  /// Keep distinct left and right wheel tick counts.
  void OnTicksChanged(const uint32_t& value) override {
    if (controller_ == 0) left_ticks = value;
    if (controller_ == 1) right_ticks = value;
  }
  /// Capture blade RPM and flag unexpected RPM readings from 2040 wheel controllers.
  void OnRPMChanged(const double& value) override {
    if (controller_ == 2) blade_rpm = value;
    else wheel_rpm_reported = true;
  }
  /// Retain only the left motor temperature for the sensor assertion.
  void OnMotorTemperatureChanged(const double& value) override {
    if (controller_ == 0) left_motor_temp = value;
  }
  uint8_t controller_{UINT8_MAX};
};

class Gps final : public GpsServiceInterfaceBase {
 public:
  /// Attach to the GPS service for fix timing and RTCM checks.
  explicit Gps(serviceif::Context ctx) : GpsServiceInterfaceBase(service_ids::GPS, ctx) {}
  std::atomic<bool> connected{};
  std::atomic<unsigned> fixes{};
  std::atomic<uint64_t> capture{}, received{};
  std::atomic<double> horizontal{0};
  std::atomic<unsigned> motion{};
 private:
  /// Request UBX at the fixture receiver's serial settings.
  bool OnConfigurationRequested(uint16_t) override {
    StartTransaction(true);
    SetRegisterBaudrate(921600);
    SetRegisterProtocol(ProtocolType::UBX);
    SetRegisterUart(0);
    return CommitTransaction();
  }
  /// Mark the GPS link ready for correction data.
  void OnServiceConnected(uint16_t) override { connected = true; }
  /// Record the receiver capture time carried in the transaction header.
  void OnTransactionStart(uint64_t timestamp) override { capture = timestamp; }
  /// Preserve the reported horizontal uncertainty, including missing values.
  void OnPositionHorizontalAccuracyChanged(const double& value) override { horizontal = value; }
  /// Count fixes that carry measured ENU velocity.
  void OnMotionVectorENUChanged(const double*, uint32_t) override { ++motion; }
  /// Record local arrival time in microseconds before making the fix count visible.
  void OnTransactionEnd() override {
    received = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch()).count();
    ++fixes;
  }
};

class Panel final : public HighLevelServiceInterfaceBase {
 public:
  /// Connect the test client to panel events and display updates.
  explicit Panel(serviceif::Context ctx) : HighLevelServiceInterfaceBase(service_ids::HIGH_LEVEL, ctx) {}
  std::atomic<unsigned> events{};
  /// Copy the latest action while excluding concurrent event delivery.
  std::string action() { const std::scoped_lock lock(mutex_); return text_; }
 private:
  /// Store a length-delimited panel action and count its delivery.
  void OnActionChanged(const char* value, uint32_t length) override {
    const std::scoped_lock lock(mutex_);
    text_.assign(value, length);
    ++events;
  }
  std::mutex mutex_;
  std::string text_;
};

/// Check hostname resolution and byte delivery against a loopback GPS listener.
void tcp_hostname() {
  const int listener = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  require(listener >= 0, "TCP receiver socket");
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  require(::bind(listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 && ::listen(listener, 1) == 0,
      "TCP receiver loopback listener");
  socklen_t address_size = sizeof(address);
  require(::getsockname(listener, reinterpret_cast<sockaddr*>(&address), &address_size) == 0, "TCP receiver port");
  SerialPort receiver("tcp://localhost:" + std::to_string(ntohs(address.sin_port)), 921600, true);
  const auto deadline = Clock::now() + 2200ms;
  int connection = -1;
  do {
    if (receiver.connect(Clock::now())) connection = ::accept4(listener, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
    if (connection >= 0) break;
    std::this_thread::sleep_for(10ms);
  } while (Clock::now() < deadline);
  require(connection >= 0, "GPS TCP hostname did not resolve and connect");
  const uint8_t bytes[]{0xd3, 0x00, 0x11};
  require(receiver.write(bytes), "GPS TCP payload");
  pollfd data{.fd = connection, .events = POLLIN, .revents = 0};
  require(::poll(&data, 1, 200) > 0, "GPS TCP did not deliver payload");
  std::array<uint8_t, 3> buffer{};
  require(::read(connection, buffer.data(), buffer.size()) == 3 && std::ranges::equal(bytes, buffer), "GPS TCP bytes changed");
  ::close(connection);
  ::close(listener);
}

/// Append controller-specific settings and the fixture UART path to the bridge configuration.
void esc_config(std::ostream& out, const char* name, const Tty& tty, bool yfr4) {
  out << name << ".port=" << tty.name << '\n' << name << ".type=" << (yfr4 ? "xesc_yfr4" : "xesc_2040") << '\n'
      << name << ".motor_current_limit=8\n" << name << ".min_pcb_temp=0\n" << name << ".max_pcb_temp=80\n";
  if (!yfr4) {
    out << name << ".acceleration=2\n" << name << ".has_motor_temp=true\n"
        << name << ".min_motor_temp=0\n" << name << ".max_motor_temp=80\n";
    for (size_t i = 0; i < 8; ++i) out << name << ".hall_table_" << i << '=' << i << '\n';
  }
}

/// Attempt a drive claim from a second UDP port and report whether it receives a reply.
bool other_client_claims(const serviceif::Context& context) {
  const auto endpoint = context.serviceDiscovery->GetServiceInfo(service_ids::DIFF_DRIVE);
  require(endpoint != nullptr, "drive service missing during claimant test");
  const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  require(fd >= 0, "second client socket");
  sockaddr_in my{};
  my.sin_family = AF_INET;
  my.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  require(::bind(fd, reinterpret_cast<sockaddr*>(&my), sizeof(my)) == 0, "second client bind");
  socklen_t address_size = sizeof(my);
  require(::getsockname(fd, reinterpret_cast<sockaddr*>(&my), &address_size) == 0, "second client endpoint");
  sockaddr_in peer{};
  peer.sin_family = AF_INET;
  peer.sin_addr.s_addr = htonl(endpoint->ip);
  peer.sin_port = htons(endpoint->port);
  struct __attribute__((packed)) Packet { datatypes::XbotHeader header; datatypes::ClaimPayload claim; };
  const Packet packet{.header = {.protocol_version = 1, .message_type = datatypes::MessageType::CLAIM,
      .service_id = service_ids::DIFF_DRIVE, .payload_size = sizeof(datatypes::ClaimPayload)},
      .claim = {.target_ip = INADDR_LOOPBACK, .target_port = ntohs(my.sin_port), .heartbeat_micros = 1000000}};
  require(::sendto(fd, &packet, sizeof(packet), 0, reinterpret_cast<sockaddr*>(&peer), sizeof(peer)) == sizeof(packet),
      "second client claim send");
  pollfd wait{.fd = fd, .events = POLLIN, .revents = 0};
  const bool received = ::poll(&wait, 1, 150) > 0;
  ::close(fd);
  return received;
}

/// Exercise the bridge executable against simulated UARTs, including link loss and recovery.
void run(const char* executable) {
  Fixture fixture;
  char directory[] = "/tmp/openmower-v1-wire-XXXXXX";
  require(::mkdtemp(directory) != nullptr, "temporary directory");
  const auto config = std::filesystem::path(directory) / "bridge.cfg";
  {
    std::ofstream out(config);
    out << "board_port=" << fixture.board.name << "\ngps_port=" << fixture.gps.name
        << "\ncommissioned=true\nenable_blade=true\nboard_startup_ms=0\nesc_startup_ms=0\nwheel_distance_m=0.4\nwheel_ticks_per_m=1000\n";
    esc_config(out, "left", fixture.left, false);
    esc_config(out, "right", fixture.right, false);
    esc_config(out, "blade", fixture.blade, true);
  }
  Process bridge{::fork()};
  require(bridge.pid >= 0, "fork bridge");
  if (bridge.pid == 0) { ::execl(executable, executable, "--config", config.c_str(), nullptr); ::_exit(127); }

  const auto context = serviceif::Start(false, "127.0.0.1");
  Emergency emergency(context);
  Drive drive(context);
  Mower mower(context);
  EscTelemetry esc(context);
  Gps gps(context);
  Meta meta(context);
  Panel panel(context);
  emergency.Start(); drive.Start(); mower.Start(); esc.Start(); gps.Start(); meta.Start(); panel.Start();
  try {
    const auto until = [&](auto done, Clock::duration timeout, bool heartbeat, bool command) {
      const auto deadline = Clock::now() + timeout;
      do {
        fixture.step();
        if (heartbeat) emergency.beat();
        if (command) { drive.command(0.3, 0.2); mower.SendMowerSpeed(0.3F); }
        if (done()) return true;
        std::this_thread::sleep_for(20ms);
      } while (Clock::now() < deadline);
      return false;
    };
    require(until([&] { return emergency.reason == 0 && gps.connected; }, 5s, true, false), "bridge services did not become ready");
    require(fixture.ll_beats >= 4, "board did not receive zero-output heartbeats");
    const auto panel_mode = HighLevelStatus::AUTONOMOUS;
    require(panel.SendStateID(panel_mode) && panel.SendGpsQuality(0.75F), "panel wire request failed");
    require(until([&] { return fixture.panel_state.current_mode == static_cast<uint8_t>(panel_mode) &&
        fixture.panel_state.gps_quality == 75; }, 500ms, true, false), "panel mode and GPS quality did not reach V1 board");
    const auto button = [&](uint8_t id, uint8_t duration) {
      fixture.board.send(encode_packet(ll_ui_event{PACKET_ID_LL_UI_EVENT, id, duration, 0}));
    };
    button(3, 0);
    require(until([&] { return panel.events == 1 && panel.action() == "v1/start"; }, 250ms, true, false),
        "V1 start gesture did not cross the xbot panel service");
    button(3, 0);
    button(6, 1);
    until([] { return false; }, 120ms, true, false);
    require(panel.events == 1, "duplicate or short lock gesture produced an action");
    button(6, 2);
    require(until([&] { return panel.events == 2 && panel.action() == "v1/reset_emergency"; }, 250ms, true, false),
        "V1 very-long lock gesture did not cross the wire");
    button(5, 2);
    require(until([&] { return panel.events == 3 && panel.action() == "v1/delete_maps"; }, 250ms, true, false),
        "V1 very-long S2 gesture collapsed into ordinary S2");
    require(until([&] { return fixture.l > 0.24 && fixture.r < -0.32 && fixture.m > 0.29 && mower.rpm == 2500 &&
        drive.speed > 0.001 && drive.yaw > 0.001; }, 2s, true, true), "duty, measured RPM or independent odometry did not follow command");
    require(until([&] { return esc.left_motor_temp == 26 && esc.blade_rpm == 2500 &&
        esc.left_ticks > 0 && esc.right_ticks > 0; }, 1s, true, true),
        "measured ESC telemetry did not cross the bridge extension");
    require(!esc.wheel_rpm_reported, "a 2040 controller was reported as measuring RPM");
    require(!other_client_claims(context), "active client lost its lease to a second claimant");
    auto version = uint16_t{};
    require(meta.CallGetMajorVersion(version, 200) && version == 1, "bridge contract version");
    std::vector<uint8_t> corrections(317);
    for (size_t i = 0; i < corrections.size(); ++i) corrections[i] = static_cast<uint8_t>(i);
    require(gps.SendRTCM(corrections.data(), 255) && gps.SendRTCM(corrections.data() + 255, 62), "RTCM chunks were rejected");
    if (!until([&] { return fixture.receiver.size() >= corrections.size(); }, 500ms, true, true)) {
      const bool matches_prefix = std::equal(fixture.receiver.begin(), fixture.receiver.end(), corrections.begin());
      throw std::runtime_error("missing short RTCM tail (" + std::to_string(fixture.receiver.size()) + " of " +
          std::to_string(corrections.size()) + " bytes received, expected prefix match " +
          (matches_prefix ? "yes" : "no") + ")");
    }
    require(fixture.receiver == corrections, "RTCM bytes changed order or value");
    const std::string nmea = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
    fixture.gps.send({reinterpret_cast<const uint8_t*>(nmea.data()), nmea.size()});
    require(until([&] { return gps.fixes == 1; }, 750ms, true, true), "standalone serial GGA did not cross xbot");
    require(gps.received >= gps.capture && gps.received - gps.capture >= 390'000 &&
        gps.received - gps.capture < 700'000 && std::isnan(gps.horizontal) && gps.motion == 0,
        "GGA without GST lost its original capture time or invented covariance/course");
    fixture.gps.send(pvt(1000));
    require(until([&] { return gps.fixes == 2; }, 500ms, true, true), "first serial NAV-PVT did not cross xbot");
    const auto first_capture = gps.capture.load();
    require(first_capture > 0 && gps.received >= first_capture && gps.received - first_capture < 100'000,
        "first GPS capture timestamp did not use daemon steady microseconds");
    const auto elapsed_ms = [](uint64_t capture) {
      const auto now = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch()).count();
      return static_cast<uint32_t>((now - capture) / 1000);
    };
    fixture.gps.send(pvt(1000 + elapsed_ms(first_capture) + 85));
    until([] { return false; }, 110ms, true, true);
    require(gps.fixes == 2, "one early NAV-PVT sample changed the startup phase");
    const auto calibrated_epoch = 1000 + elapsed_ms(first_capture) + 85;
    fixture.gps.send(pvt(calibrated_epoch));
    require(until([&] { return gps.fixes == 3; }, 500ms, true, true),
        "live serial stream did not recover from the initial capture phase error");
    const auto calibrated_capture = gps.capture.load();
    until([] { return false; }, 1800ms, true, true);
    fixture.gps.send(pvt(calibrated_epoch + 100));
    fixture.gps.send(pvt(calibrated_epoch + 200));
    until([] { return false; }, 100ms, true, true);
    require(gps.fixes == 3, "held ordered NAV-PVT samples crossed the shipping bridge xbot boundary");
    fixture.gps.send(pvt(calibrated_epoch + elapsed_ms(calibrated_capture) - 100));
    require(until([&] { return gps.fixes == 4; }, 500ms, true, true), "current NAV-PVT did not recover after old burst");
    require(gps.received >= gps.capture && gps.received - gps.capture > 70'000 && gps.received - gps.capture < 200'000,
        "native bridge restamped a delayed but usable NAV-PVT transaction at transmission");
    const auto before_loss = Clock::now();
    fixture.board_live = false;
    require(until([&] { return fixture.l == 0 && fixture.r == 0 && fixture.m == 0 &&
        (emergency.reason & EmergencyReason::SERVICE_NOT_READY) != 0; }, 1500ms, true, true),
        "UART loss did not stop targets and report unreadiness over xbot");
    fixture.board_live = true;
    require(until([&] { return emergency.reason == 0; }, 1s, true, false), "fresh board evidence did not recover");
    require(fixture.l == 0 && fixture.r == 0 && fixture.m == 0, "old target resumed after board recovery");
    const xbot::datatypes::XbotHeader held{.protocol_version = 1, .message_type = xbot::datatypes::MessageType::DATA,
        .service_id = service_ids::DIFF_DRIVE, .arg2 = 0, .sequence_no = 10000,
        .timestamp = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
            before_loss.time_since_epoch()).count()), .payload_size = 6 * sizeof(double)};
    std::vector<uint8_t> delayed(sizeof(held) + held.payload_size);
    const double delayed_twist[6]{0.7, 0, 0, 0, 0, 0};
    std::memcpy(delayed.data(), &held, sizeof(held));
    std::memcpy(delayed.data() + sizeof(held), delayed_twist, sizeof(delayed_twist));
    require(context.io->SendData(service_ids::DIFF_DRIVE, delayed), "send held command from the active client socket");
    until([] { return false; }, 180ms, true, false);
    require(fixture.l == 0 && fixture.r == 0, "held, previously unseen target armed after UART loss");
    require(until([&] { return fixture.l > 0.24 && fixture.m > 0.29; }, 1s, true, true), "fresh target did not rearm");
    require(until([&] { return fixture.l == 0 && fixture.r == 0 && fixture.m == 0; }, 1500ms, false, true), "application heartbeat expiry did not stop targets");
    serviceif::Stop();
  } catch (...) {
    serviceif::Stop();
    std::filesystem::remove_all(directory);
    throw;
  }
  std::filesystem::remove_all(directory);
}
}  // namespace

/// Run GPS TCP and end-to-end wire tests with the supplied bridge executable.
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  try { tcp_hostname(); run(argv[1]); }
  catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
