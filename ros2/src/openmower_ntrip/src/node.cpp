#include <ros_ntrip_client/ntrip_client.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <stdexcept>
#include <string>

namespace {
/// Validate a fixed geographic position and format a checksummed GGA sentence using current UTC.
std::string gga(double lat, double lon, double height) {
  if (!std::isfinite(lat) || std::abs(lat) > 90 || !std::isfinite(lon) || std::abs(lon) > 180 || !std::isfinite(height))
    throw std::invalid_argument("Invalid fixed GGA position");
  const auto now = std::time(nullptr);
  std::tm utc{};
  gmtime_r(&now, &utc);
  const int degrees_lat = static_cast<int>(std::abs(lat));
  const int degrees_lon = static_cast<int>(std::abs(lon));
  char body[160];
  std::snprintf(body, sizeof(body), "GPGGA,%02d%02d%02d,%02d%09.6f,%c,%03d%09.6f,%c,1,08,1.0,%.2f,M,0,M,,", utc.tm_hour,
                utc.tm_min, utc.tm_sec, degrees_lat, (std::abs(lat) - degrees_lat) * 60, lat < 0 ? 'S' : 'N',
                degrees_lon, (std::abs(lon) - degrees_lon) * 60, lon < 0 ? 'W' : 'E', height);
  unsigned checksum = 0;
  for (const char* p = body; *p; ++p) checksum ^= static_cast<unsigned char>(*p);
  char suffix[8];
  std::snprintf(suffix, sizeof(suffix), "*%02X", checksum);
  return std::string("$") + body + suffix;
}

class ClientNode : public rclcpp::Node {
 public:
  /// Configure caster access, fixed or live GGA updates and ROS correction and status publishers.
  ClientNode() : Node("ntrip_client") {
    using Config = ros_ntrip_client::NtripClientConfig;
    Config cfg;
    auto setting = [this](const char* name, auto& value) { value = declare_parameter(name, value); };
    setting("host", cfg.host);
    setting("port", cfg.port);
    setting("mountpoint", cfg.mountpoint);
    setting("username", cfg.username);
    setting("password", cfg.password);
    setting("user_agent", cfg.user_agent);
    setting("ntrip_version", cfg.ntrip_version);
    setting("tls_enabled", cfg.tls_enabled);
    setting("tls_verify_peer", cfg.tls_verify_peer);
    setting("tls_server_name", cfg.tls_server_name);
    setting("tls_ca_cert_file", cfg.tls_ca_cert_file);
    setting("tls_ca_cert_path", cfg.tls_ca_cert_path);
    setting("tls_client_cert_file", cfg.tls_client_cert_file);
    setting("tls_client_key_file", cfg.tls_client_key_file);
    setting("tls_client_key_password", cfg.tls_client_key_password);
    setting("connect_timeout_sec", cfg.connect_timeout_sec);
    setting("read_timeout_sec", cfg.read_timeout_sec);
    setting("session_start_timeout_sec", cfg.session_start_timeout_sec);
    setting("rtcm_timeout_sec", cfg.rtcm_timeout_sec);
    setting("adaptive_reconnect", cfg.adaptive_reconnect);
    setting("adaptive_burst_max_attempts", cfg.adaptive_burst_max_attempts);
    setting("adaptive_burst_window_sec", cfg.adaptive_burst_window_sec);
    setting("adaptive_slow_after_sec", cfg.adaptive_slow_after_sec);
    setting("adaptive_slow_interval_sec", cfg.adaptive_slow_interval_sec);
    setting("reconnect_initial_delay_sec", cfg.reconnect_initial_delay_sec);
    setting("reconnect_max_delay_sec", cfg.reconnect_max_delay_sec);
    setting("reconnect_backoff_multiplier", cfg.reconnect_backoff_multiplier);
    setting("transport_reconnect_initial_delay_sec", cfg.transport_reconnect_initial_delay_sec);
    setting("transport_reconnect_max_delay_sec", cfg.transport_reconnect_max_delay_sec);
    setting("transport_reconnect_backoff_multiplier", cfg.transport_reconnect_backoff_multiplier);
    setting("max_attempts", cfg.max_attempts);
    setting("send_initial_gga", cfg.send_initial_gga);
    if (cfg.host.empty() || cfg.mountpoint.empty() || cfg.port <= 0 || cfg.port > 65535) {
      throw std::invalid_argument("Set the NTRIP host, mountpoint and port in mower_params.yaml");
    }
    const bool fixed = declare_parameter("use_fixed_gga_position", false);
    const double interval = declare_parameter("gga_send_interval_sec", 0.0);
    const double lat = declare_parameter("fixed_latitude_deg", 0.0);
    const double lon = declare_parameter("fixed_longitude_deg", 0.0);
    const double height = declare_parameter("fixed_altitude_m", 0.0);
    if (!std::isfinite(interval) || interval < 0 || (interval > 0 && interval < 0.1))
      throw std::invalid_argument("GGA interval must be zero or at least 0.1 seconds");
    correction_ = create_publisher<std_msgs::msg::UInt8MultiArray>("hardware/rtcm", 16);
    state_ = create_publisher<std_msgs::msg::String>("ntrip/status", rclcpp::QoS(1).transient_local());
    client_ = std::make_unique<ros_ntrip_client::NtripClient>(cfg);
    if (fixed)
      client_->updateGgaSentence(gga(lat, lon, height));
    else {
      uplink_ = create_subscription<std_msgs::msg::String>("hardware/gga", 5, [this](const std_msgs::msg::String& msg) {
        if (msg.data.empty()) {
          clear_live_gga();
          return;
        }
        if (msg.data.size() > 128 || (msg.data.rfind("$GPGGA,", 0) != 0 && msg.data.rfind("$GNGGA,", 0) != 0)) return;
        last_sentence_ = msg.data;
        received_ = std::chrono::steady_clock::now();
        client_->updateGgaSentence(last_sentence_);
      });
      // The hardware may produce a sentence every ten seconds. Expire the
      // cached reconnect position if the position stream stops altogether.
      expiry_ = create_wall_timer(std::chrono::seconds(1), [this] {
        if (!last_sentence_.empty() && std::chrono::steady_clock::now() - received_ > std::chrono::seconds(12)) {
          clear_live_gga();
        }
      });
    }
    if (interval > 0)
      timer_ = create_wall_timer(std::chrono::duration<double>(interval), [this, fixed, lat, lon, height, interval] {
        if (fixed)
          client_->updateGgaSentence(gga(lat, lon, height));
        else if (!last_sentence_.empty() &&
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - received_).count() <=
                     std::min(12., std::max(5., 2 * interval)))
          client_->updateGgaSentence(last_sentence_);
      });
    if (!client_->start(
            [this](const std::vector<std::uint8_t>& frame) {
              std_msgs::msg::UInt8MultiArray msg;
              msg.data = frame;
              correction_->publish(msg);
            },
            [this](const ros_ntrip_client::StatusEvent& event) {
              std_msgs::msg::String msg;
              msg.data = ros_ntrip_client::toString(event.code);
              state_->publish(msg);
            }))
      throw std::runtime_error("NTRIP worker could not start");
  }
  /// Stop client callbacks before destroying their ROS publishers.
  ~ClientNode() override {
    if (client_) client_->stop();
  }

 private:
  /// Withdraw stale or invalidated hardware position data from the reconnect cache.
  void clear_live_gga() {
    if (last_sentence_.empty()) return;
    last_sentence_.clear();
    client_->updateGgaSentence({});
  }

  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr correction_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr uplink_;
  rclcpp::TimerBase::SharedPtr timer_, expiry_;
  std::unique_ptr<ros_ntrip_client::NtripClient> client_;
  std::chrono::steady_clock::time_point received_{};
  std::string last_sentence_;
};
}  // namespace

/// Run the ROS NTRIP client node until shutdown.
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClientNode>());
  rclcpp::shutdown();
  return 0;
}
