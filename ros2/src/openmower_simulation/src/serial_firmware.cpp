// SPDX-License-Identifier: GPL-3.0-or-later
#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <GeographicLib/UTMUPS.hpp>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <stdexcept>
#include <system_error>

#include "ll_datatypes.h"
#include "plant_io.hpp"
#include "serial.hpp"
#include "vesc_driver/vesc_packet.h"
#include "xesc_2040_driver/xesc_2040_datatypes.h"

namespace {
using openmower::sim::Clock;
using openmower::sim::Observation;
using openmower::sim::Plant;
using openmower::v1::Bytes;
using openmower::v1::CobsFrames;
using openmower::v1::encode_packet;
using namespace std::chrono_literals;

/// Wall-clock interval between emulated serial device updates.
constexpr auto step_period = 20ms;
/// Maximum age of wheel and blade duty commands before substituting zero.
constexpr auto command_timeout = 500ms;
/// Plant latch mask mapped to the V1 mainboard emergency latch.
constexpr uint16_t simulated_latch = 1u;
/// Plant stop input mapped to the V1 board stop bit.
constexpr uint16_t simulated_stop = 1u << 2;
/// Plant heartbeat timeout that also triggers the board latch report.
constexpr uint16_t simulated_timeout = 1u << 6;

class Tty {
 public:
  /// Create a raw pseudoterminal pair with a nonblocking firmware endpoint.
  Tty() {
    if (::openpty(&master_, &slave_, nullptr, nullptr, nullptr) < 0) fail("openpty");
    try {
      termios settings{};
      if (::tcgetattr(slave_, &settings) < 0) fail("tcgetattr");
      ::cfmakeraw(&settings);
      if (::tcsetattr(slave_, TCSANOW, &settings) < 0 || ::fcntl(master_, F_SETFL, O_NONBLOCK) < 0 ||
          ::fcntl(master_, F_SETFD, FD_CLOEXEC) < 0 || ::fcntl(slave_, F_SETFD, FD_CLOEXEC) < 0)
        fail("configure PTY");
      char path[128]{};
      if (const auto error = ::ttyname_r(slave_, path, sizeof(path)); error != 0) {
        throw std::system_error(error, std::generic_category(), "ttyname_r");
      }
      path_ = path;
    } catch (...) {
      close();
      throw;
    }
  }

  /// Reserve both PTY descriptors for a single owner.
  Tty(const Tty&) = delete;
  /// Prevent reassignment of the simulated device's descriptors.
  Tty& operator=(const Tty&) = delete;
  /// Close both ends of the emulated UART.
  ~Tty() {
    close();
  }

  /// Return the slave device path for the native bridge.
  const std::string& path() const {
    return path_;
  }

  /// Borrow pending bridge bytes until the next nonblocking read.
  Bytes read() {
    const auto count = ::read(master_, input_.data(), input_.size());
    if (count < 0 && errno != EAGAIN && errno != EINTR) fail("read simulated serial device");
    return Bytes(input_).first(count > 0 ? static_cast<size_t>(count) : 0);
  }

  /// Attempt one nonblocking transmission of a periodic device sample.
  void send(Bytes bytes) {
    // These are periodic snapshots. Discard a frame on PTY backpressure and
    // resynchronize on the next COBS delimiter or receiver frame.
    const auto written = ::write(master_, bytes.data(), bytes.size());
    if (written < 0 && errno != EAGAIN && errno != EINTR) fail("write simulated serial device");
  }

 private:
  /// Report the failed PTY operation and its current errno.
  [[noreturn]] static void fail(const char* operation) {
    throw std::system_error(errno, std::generic_category(), operation);
  }

  /// Release both descriptors during teardown or failed setup.
  void close() {
    ::close(master_);
    ::close(slave_);
  }

  int master_{-1};
  int slave_{-1};
  std::string path_;
  std::array<uint8_t, 4096> input_{};
};

/// Copy a size-checked frame into a packed device packet.
template <typename Packet>
Packet unpack(Bytes frame) {
  Packet packet{};
  std::memcpy(&packet, frame.data(), sizeof(packet));
  return packet;
}

class Board {
 public:
  /// Return the mainboard UART path for the bridge configuration.
  const std::string& path() const {
    return tty_.path();
  }

  /// Process heartbeats and echo configuration requests as board readback.
  void read(Plant& plant) {
    for (auto& frame : frames_.consume(tty_.read())) {
      if (frame.front() == PACKET_ID_LL_HEARTBEAT && frame.size() == sizeof(ll_heartbeat)) {
        const auto beat = unpack<ll_heartbeat>(frame);
        plant.heartbeat(beat.emergency_requested ? simulated_latch : 0,
                        beat.emergency_release_requested ? simulated_latch : 0);
        connected_ = true;
      } else if (frame.front() == PACKET_ID_LL_HIGH_LEVEL_CONFIG_REQ && frame.size() > 3) {
        frame.front() = PACKET_ID_LL_HIGH_LEVEL_CONFIG_RSP;
        tty_.send(CobsFrames::encode(Bytes(frame).first(frame.size() - 2)));
      }
    }
  }

  /// Emit mainboard status and IMU frames once the bridge is connected.
  void report(const Observation& sample) {
    if (!connected_) return;
    ll_status status{};
    status.type = PACKET_ID_LL_STATUS;
    status.status_bitmask = LL_STATUS_BIT_INITIALIZED | LL_STATUS_BIT_RASPI_POWER;
    if (sample.charging) status.status_bitmask |= LL_STATUS_BIT_CHARGING;
    if (sample.rain) status.status_bitmask |= LL_STATUS_BIT_RAIN;
    if (sample.reasons & (simulated_latch | simulated_timeout)) status.emergency_bitmask |= LL_EMERGENCY_BIT_LATCH;
    if (sample.reasons & simulated_stop) status.emergency_bitmask |= LL_EMERGENCY_BIT_STOP;
    status.v_charge = sample.contact ? 32.0F : 0.0F;
    status.v_system = static_cast<float>(sample.battery);
    status.charging_current = sample.charging ? 2.0F : 0.0F;
    status.batt_percentage = static_cast<uint8_t>(std::clamp((sample.battery - 23.0) / 5.0, 0.0, 1.0) * 100);
    tty_.send(encode_packet(status));

    ll_imu imu{};
    imu.type = PACKET_ID_LL_IMU;
    imu.dt_millis = step_period.count();
    imu.acceleration_mss[2] = 9.81F;
    imu.gyro_rads[2] = static_cast<float>(sample.motion.yaw_rate);
    tty_.send(encode_packet(imu));
  }

 private:
  Tty tty_;
  CobsFrames frames_;
  bool connected_{};
};

class WheelEsc {
 public:
  /// Return this wheel controller's emulated port.
  const std::string& path() const {
    return tty_.path();
  }

  /// Accept finite, in-range duties from complete xESC 2040 control frames.
  void read(Clock::time_point now) {
    for (const auto& frame : frames_.consume(tty_.read())) {
      if (frame.front() != XESC2040_MSG_TYPE_CONTROL || frame.size() != sizeof(Xesc2040ControlPacket)) continue;
      const auto command = unpack<Xesc2040ControlPacket>(frame);
      if (!std::isfinite(command.duty_cycle) || std::abs(command.duty_cycle) > 1.0) continue;
      duty_ = command.duty_cycle;
      seen_ = now;
    }
  }

  /// Return the last wheel command or zero after its watchdog expires.
  double duty(Clock::time_point now) const {
    return now - seen_ <= command_timeout ? duty_ : 0;
  }

  /// Integrate absolute wheel ticks and send measured direction in a separate status field.
  void report_wheel(const Observation& sample, Clock::time_point now, double velocity, double ticks_per_m, double dt) {
    if (seen_ == Clock::time_point{}) return;
    ticks_ += std::abs(velocity) * ticks_per_m * dt;
    Xesc2040StatusPacket status{};
    status.message_type = XESC2040_MSG_TYPE_STATUS;
    status.seq = sequence_++;
    status.fw_version_major = 1;
    status.voltage_input = sample.battery;
    status.temperature_pcb = 24;
    status.temperature_motor = 25;
    status.duty_cycle = duty(now);
    status.tacho = status.tacho_absolute = static_cast<uint32_t>(static_cast<uint64_t>(ticks_));
    status.direction = velocity < 0;
    tty_.send(encode_packet(status));
  }

 private:
  Tty tty_;
  CobsFrames frames_;
  Clock::time_point seen_{};
  double duty_{}, ticks_{};
  uint32_t sequence_{};
};

class BladeEsc {
 public:
  /// Motor pole pairs used to convert simulated mechanical RPM to VESC electrical RPM.
  static constexpr int pole_pairs = 7;

  /// Return the simulated mini blade controller port.
  const std::string& path() const {
    return tty_.path();
  }

  /// Reassemble short VESC frames, handle queries and timestamp valid duty commands.
  void read(Clock::time_point now) {
    const auto input = tty_.read();
    pending_.insert(pending_.end(), input.begin(), input.end());
    size_t cursor = 0;
    while (cursor + 2 <= pending_.size()) {
      const auto size = pending_[cursor + 1];
      if (pending_[cursor] != vesc_driver::VescFrame::VESC_SOF_VAL_SMALL_FRAME || (size != 1 && size != 5)) {
        ++cursor;
        continue;
      }
      const auto frame_size = static_cast<size_t>(size) + vesc_driver::VescFrame::VESC_MIN_FRAME_SIZE;
      if (cursor + frame_size > pending_.size()) break;
      const auto body = Bytes(pending_).subspan(cursor + 2, size);
      const auto expected = (pending_[cursor + 2 + size] << 8) | pending_[cursor + 3 + size];
      if (pending_[cursor + frame_size - 1] != vesc_driver::VescFrame::VESC_EOF_VAL || checksum(body) != expected) {
        ++cursor;
        continue;
      }
      cursor += frame_size;
      if (body.front() == COMM_FW_VERSION && size == 1) {
        const std::array<uint8_t, 3> version{COMM_FW_VERSION, 5, 3};
        reply(version);
      } else if (body.front() == COMM_GET_VALUES && size == 1) {
        requested_values_ = true;
      } else if (body.front() == COMM_SET_DUTY && size == 5) {
        uint32_t command{};
        for (auto byte : body.subspan(1)) command = (command << 8) | byte;
        const double value = std::bit_cast<int32_t>(command) / 100000.0;
        if (std::abs(value) <= 1.0) {
          duty_ = value;
          seen_ = now;
        }
      }
    }
    pending_.erase(pending_.begin(), pending_.begin() + static_cast<std::ptrdiff_t>(cursor));
  }

  /// Suppress blade duty after the serial command deadline.
  double duty(Clock::time_point now) const {
    return now - seen_ <= command_timeout ? duty_ : 0;
  }

  /// Update motor temperature each step and return telemetry only on a values request.
  void report(const Observation& sample, Clock::time_point now, double dt) {
    const auto current = std::abs(sample.rpm) > 10 ? 1.0 : 0.0;
    temperature_ += (25.0 + 8.0 * std::abs(sample.rpm) / 3300.0 - temperature_) * dt / 15.0;
    if (!requested_values_) return;
    requested_values_ = false;
    std::array<uint8_t, FAULT_CODE + 1> values{COMM_GET_VALUES};
    const auto put = [&values](size_t offset, size_t width, int32_t value) {
      auto word = static_cast<uint32_t>(value);
      while (width > 0) {
        values[offset + --width] = static_cast<uint8_t>(word);
        word >>= 8;
      }
    };
    put(TEMP_MOS, 2, 290);
    put(TEMP_MOTOR, 2, std::lround(temperature_ * 10));
    put(CURRENT_IN, 4, std::lround(current * 100));
    put(DUTY_NOW, 2, std::lround(duty(now) * 1000));
    put(ERPM, 4, std::lround(sample.rpm * pole_pairs));
    put(VOLTAGE_IN, 2, std::lround(sample.battery * 10));
    reply(values);
  }

 private:
  /// Compute the VESC payload CRC for requests and replies.
  static uint16_t checksum(Bytes body) {
    vesc_driver::VescFrame::CRC crc;
    crc.process_bytes(body.data(), body.size());
    return crc.checksum();
  }

  /// Send a short VESC frame with a big-endian checksum and end marker.
  void reply(Bytes body) {
    std::vector<uint8_t> frame{vesc_driver::VescFrame::VESC_SOF_VAL_SMALL_FRAME, static_cast<uint8_t>(body.size())};
    frame.insert(frame.end(), body.begin(), body.end());
    const auto crc = checksum(body);
    frame.push_back(static_cast<uint8_t>(crc >> 8));
    frame.push_back(static_cast<uint8_t>(crc));
    frame.push_back(vesc_driver::VescFrame::VESC_EOF_VAL);
    tty_.send(frame);
  }

  Tty tty_;
  std::vector<uint8_t> pending_;
  Clock::time_point seen_{};
  double duty_{}, temperature_{25.0};
  bool requested_values_{};
};

/// Wrap elapsed milliseconds into the receiver's GPS time-of-week field.
constexpr int32_t receiver_time_of_week(std::chrono::milliseconds elapsed) {
  return static_cast<int32_t>((elapsed % std::chrono::weeks(1)).count());
}

static_assert(receiver_time_of_week(std::chrono::weeks(1) - 1ms) == 604'799'999);
static_assert(receiver_time_of_week(std::chrono::weeks(1)) == 0);
static_assert(receiver_time_of_week(std::chrono::weeks(1) + 1ms) == 1);

class Receiver {
 public:
  /// Project the geographic datum and select UBX or NMEA output.
  Receiver(double lat, double lon, bool nmea) : nmea_(nmea) {
    GeographicLib::UTMUPS::Forward(lat, lon, zone_, north_, east_, northing_);
  }
  /// Return the emulated GPS receiver port.
  const std::string& path() const {
    return tty_.path();
  }

  /// Drain input and emit a geographic position from simulated chassis motion at 10 Hz.
  void step(const Observation& sample, Clock::time_point now) {
    tty_.read();  // Corrections would arrive over this link on a real receiver.
    if (now < next_) return;
    next_ = now + 100ms;

    double lat, lon;
    GeographicLib::UTMUPS::Reverse(zone_, north_, east_ + sample.x, northing_ + sample.y, lat, lon);
    if (nmea_) {
      report_nmea(lat, lon, sample.gps, now);
      return;
    }
    const auto east = sample.motion.forward * std::cos(sample.yaw) - sample.motion.lateral * std::sin(sample.yaw);
    const auto north = sample.motion.forward * std::sin(sample.yaw) + sample.motion.lateral * std::cos(sample.yaw);
    const auto course = std::atan2(east, north) * 180.0 / std::numbers::pi;

    // UBX-NAV-PVT reports GNSS position and course over ground for this single-antenna receiver.
    std::array<uint8_t, 100> packet{0xb5, 0x62, 1, 7, 92, 0};
    const auto write = [&packet](size_t offset, int32_t value) {
      auto bits = static_cast<uint32_t>(value);
      for (size_t byte = 0; byte < 4; ++byte) {
        packet[6 + offset + byte] = static_cast<uint8_t>(bits);
        bits >>= 8;
      }
    };
    write(0, receiver_time_of_week(std::chrono::duration_cast<std::chrono::milliseconds>(now - start_)));
    packet[6 + 20] = 3;                         // 3D fix
    packet[6 + 21] = sample.gps ? 0x81 : 0x41;  // Valid RTK fixed or float
    write(24, std::lround(lon * 1e7));
    write(28, std::lround(lat * 1e7));
    write(40, sample.gps ? 20 : 1000);
    write(44, sample.gps ? 30 : 1000);
    write(48, std::lround(north * 1000));
    write(52, std::lround(east * 1000));
    write(60, std::lround(std::hypot(east, north) * 1000));
    write(64, std::lround(course * 1e5));
    write(68, 25);
    write(72, 100000);
    for (size_t i = 2; i < 98; ++i) {
      packet[98] += packet[i];
      packet[99] += packet[98];
    }
    tty_.send(packet);
  }

 private:
  /// Format decimal degrees as NMEA degrees, fractional minutes and hemisphere.
  static std::string coordinate(double value, int degree_width, char positive, char negative) {
    // Round the complete coordinate so minutes carry into degrees at 60.0000000.
    constexpr int64_t resolution = 10'000'000;
    const auto scaled_minutes = std::llround(std::abs(value) * 60 * resolution);
    const auto degrees = scaled_minutes / (60 * resolution);
    const auto minutes = scaled_minutes / resolution % 60;
    std::ostringstream result;
    result << std::setfill('0') << std::setw(degree_width) << degrees << std::setw(2) << minutes
           << '.' << std::setw(7) << scaled_minutes % resolution << ',' << (std::signbit(value) ? negative : positive);
    return result.str();
  }

  /// Frame an NMEA payload with its XOR checksum and CRLF terminator.
  static std::string sentence(const std::string& payload) {
    uint8_t checksum{};
    for (const char byte : payload) checksum ^= static_cast<uint8_t>(byte);
    constexpr char hex[] = "0123456789ABCDEF";
    return '$' + payload + '*' + hex[checksum >> 4] + hex[checksum & 0x0f] + "\r\n";
  }

  /// Send a GGA position and GST uncertainties sharing one UTC epoch.
  void report_nmea(double lat, double lon, bool fixed, Clock::time_point now) {
    using namespace std::chrono;
    const auto captured = utc_start_ + duration_cast<milliseconds>(now - start_);
    const hh_mm_ss time(captured - floor<days>(captured));
    std::ostringstream utc;
    utc << std::setfill('0') << std::setw(2) << time.hours().count()
        << std::setw(2) << time.minutes().count() << std::setw(2) << time.seconds().count()
        << '.' << std::setw(3) << time.subseconds().count();
    const auto epoch = utc.str();
    const auto position = "GPGGA," + epoch + ',' + coordinate(lat, 2, 'N', 'S') + ',' + coordinate(lon, 3, 'E', 'W');
    const auto gga = position + (fixed ? ",4,12,0.8,0.0,M,0.0,M,," : ",5,12,2.0,0.0,M,0.0,M,,");
    const auto gst = "GPGST," + epoch + (fixed ? ",0.03,0.02,0.02,0.0,0.02,0.02,0.03" :
                                           ",1.0,1.0,1.0,0.0,1.0,1.0,1.0");
    const auto frames = sentence(gga) + sentence(gst);
    tty_.send(Bytes(reinterpret_cast<const uint8_t*>(frames.data()), frames.size()));
  }

  Tty tty_;
  bool nmea_;
  int zone_{};
  bool north_{};
  double east_{}, northing_{};
  const Clock::time_point start_{Clock::now()};
  const std::chrono::sys_time<std::chrono::milliseconds> utc_start_{
      std::chrono::floor<std::chrono::milliseconds>(std::chrono::system_clock::now())};
  Clock::time_point next_{};
};

class SerialFirmware {
 public:
  /// Configure plant, receiver and wheel calibration and start the serial update timer.
  explicit SerialFirmware(rclcpp::Node& node)
      : node_(node),
        plant_(openmower::sim::plant_from_parameters(node)),
        io_(node, plant_),
        receiver_(node.declare_parameter("datum_lat", 50.0), node.declare_parameter("datum_long", 9.0),
                  node.declare_parameter("gps_nmea", false)),
        separation_(node.declare_parameter("wheel_distance_m", 0.376)),
        ticks_per_m_(node.declare_parameter("wheel_ticks_per_m", 1600.0)),
        linear_scale_(node.declare_parameter("linear_mps_per_duty", 1.0)),
        angular_scale_(node.declare_parameter("angular_rps_per_duty", 1.0)) {
    if (!std::isfinite(separation_) || separation_ < 0.01 || separation_ > 2.0 || !std::isfinite(ticks_per_m_) ||
        ticks_per_m_ < 1.0 || ticks_per_m_ > 10000000 || !std::isfinite(linear_scale_) || linear_scale_ <= 0.0 ||
        !std::isfinite(angular_scale_) || angular_scale_ <= 0.0) {
      throw std::invalid_argument("Invalid simulated wheel calibration");
    }
    timer_ = node_.create_wall_timer(step_period, [this] { step(); });
  }

  /// Write native bridge settings for the PTYs and simulated controller calibration.
  void write_config(const std::filesystem::path& path) {
    const auto commissioned = node_.declare_parameter("commissioned", false);
    const auto blade = node_.declare_parameter("enable_blade", false);
    const auto blade_duty = node_.declare_parameter("blade_target", 0.65);
    const auto baud = node_.declare_parameter("gps_baudrate", 921600);
    std::ofstream out(path);
    out << std::setprecision(17) << std::boolalpha
        << "bind_ip=127.0.0.1\nclient_ip=127.0.0.1\nrobot_variant=Simulation\n"
        << "board_port=" << board_.path() << "\ngps_port=" << receiver_.path() << "\n"
        << "gps_baudrate=" << baud << "\ncommissioned=" << commissioned << "\nenable_blade=" << blade << '\n'
        << "wheel_distance_m=" << separation_ << "\nwheel_ticks_per_m=" << ticks_per_m_ << '\n'
        << "blade_duty=" << blade_duty << "\nboard_startup_ms=0\nesc_startup_ms=0\n";
    wheel_config(out, "left", left_.path());
    wheel_config(out, "right", right_.path());
    out << "blade.port=" << blade_.path() << "\nblade.type=xesc_mini\nblade.has_motor_temp=true\n"
        << "blade.motor_pole_pairs=" << BladeEsc::pole_pairs << '\n';
    out.close();
    if (!out) throw std::runtime_error("Could not write the V1 simulation bridge configuration");
  }

 private:
  /// Append a wheel's xESC 2040 port, limits and Hall table.
  static void wheel_config(std::ostream& out, const char* name, const std::string& path) {
    out << name << ".port=" << path << '\n'
        << name << ".type=xesc_2040\n"
        << name << ".motor_current_limit=8\n"
        << name << ".min_pcb_temp=0\n"
        << name << ".max_pcb_temp=80\n";
    out << name << ".acceleration=2\n"
        << name << ".has_motor_temp=true\n"
        << name << ".min_motor_temp=0\n"
        << name << ".max_motor_temp=80\n";
    for (unsigned index = 0; index < 8; ++index) out << name << ".hall_table_" << index << '=' << index << '\n';
  }

  /// Decode serial demand, step the plant and report live sensors to the bridge.
  void step() {
    const auto now = Clock::now();
    const auto dt = std::min(std::chrono::duration<double>(now - last_step_).count(), 0.1);
    last_step_ = now;
    board_.read(plant_);
    left_.read(now);
    right_.read(now);
    blade_.read(now);
    const auto l = left_.duty(now);
    // The production bridge applies its stock right-motor reversal on this link.
    const auto r = -right_.duty(now);
    plant_.drive((l + r) * linear_scale_ / 2.0, (r - l) * angular_scale_ / separation_);
    plant_.blade(blade_.duty(now));
    const auto target = plant_.step(dt, now);
    const auto sample = plant_.snapshot();
    io_.publish(target, sample);
    if (!sample.live) return;
    board_.report(sample);
    left_.report_wheel(sample, now, sample.wheel_vx - sample.wheel_wz * separation_ / 2.0, ticks_per_m_, dt);
    right_.report_wheel(sample, now, -(sample.wheel_vx + sample.wheel_wz * separation_ / 2.0), ticks_per_m_, dt);
    blade_.report(sample, now, dt);
    receiver_.step(sample, now);

  }

  rclcpp::Node& node_;
  Plant plant_;
  openmower::sim::PlantIO io_;
  Board board_;
  WheelEsc left_, right_;
  BladeEsc blade_;
  Receiver receiver_;
  double separation_, ticks_per_m_, linear_scale_, angular_scale_;
  Clock::time_point last_step_{Clock::now()};
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

/// Run the serial device emulator and write the configuration used to connect the V1 bridge.
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("v1_serial_firmware");
  try {
    const auto path = node->declare_parameter("bridge_config", std::string{});
    if (path.empty()) throw std::invalid_argument("bridge_config is required");
    SerialFirmware firmware(*node);
    firmware.write_config(path);
    std::cout << "V1_SERIAL_READY" << std::endl;
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
