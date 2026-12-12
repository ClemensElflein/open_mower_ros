#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

typedef struct ssl_ctx_st SSL_CTX;
typedef struct ssl_st SSL;

namespace ros_ntrip_client
{

struct NtripClientConfig
{
  std::string host;
  int port = 2101;
  std::string mountpoint;
  std::string username;
  std::string password;
  std::string user_agent = "NTRIP ros_ntrip_client/0.1";
  std::string ntrip_version = "Ntrip/2.0";
  bool tls_enabled = false;
  bool tls_verify_peer = true;
  std::string tls_server_name;
  std::string tls_ca_cert_file;
  std::string tls_ca_cert_path;
  std::string tls_client_cert_file;
  std::string tls_client_key_file;
  std::string tls_client_key_password;
  double connect_timeout_sec = 10.0;
  double read_timeout_sec = 10.0;
  double session_start_timeout_sec = 15.0;
  double rtcm_timeout_sec = 4.0;
  bool adaptive_reconnect = true;
  int adaptive_burst_max_attempts = 12;
  double adaptive_burst_window_sec = 60.0;
  double adaptive_slow_after_sec = 300.0;
  double adaptive_slow_interval_sec = 300.0;
  double reconnect_initial_delay_sec = 5.0;
  double reconnect_max_delay_sec = 300.0;
  double reconnect_backoff_multiplier = 2.0;
  double transport_reconnect_initial_delay_sec = 1.0;
  double transport_reconnect_max_delay_sec = 10.0;
  double transport_reconnect_backoff_multiplier = 1.5;
  int max_attempts = 0;
  bool send_initial_gga = false;
};

struct NtripClientCounters
{
  std::uint64_t bytes_received = 0U;
  std::uint64_t frames_published = 0U;
  std::uint64_t crc_failures = 0U;
  std::uint64_t discarded_bytes = 0U;
  std::uint64_t buffer_trimmed_bytes = 0U;
};

enum class StatusCode
{
  Info,
  Connecting,
  TcpConnected,
  TlsEstablished,
  RequestSent,
  SessionAccepted,
  StreamActive,
  AuthFailed,
  AccessForbidden,
  MountpointInvalid,
  RateLimited,
  ServiceUnavailable,
  UpstreamError,
  DnsFailed,
  ConnectFailed,
  RequestFailed,
  TransportHeaderFailed,
  ProtocolError,
  TlsError,
  SessionStartTimeout,
  RtcmTimeout,
  StreamClosed,
  SessionEmpty,
  SessionNoValidRtcm,
  Backoff,
  StreamRecovered,
  ReadFailed,
  StoppedMaxAttempts,
  RtcmCrcError,
  RtcmBufferTrimmed
};

struct StatusEvent
{
  StatusCode code = StatusCode::Info;
  std::string message;
};

/// Return the uppercase status name published by the ROS node, defaulting to INFO.
std::string toString(StatusCode code);

enum class FailureCategory
{
  None,
  Transport,
  Service
};

class NtripClient
{
public:
  using DataCallback = std::function<void(const std::vector<std::uint8_t>&)>;
  using StatusCallback = std::function<void(const StatusEvent&)>;

  /// Store caster settings and reserve parsing space without opening a connection.
  explicit NtripClient(NtripClientConfig config);
  /// Stop the client and close the worker notification pipe.
  ~NtripClient();

  /// Launch the worker and callback dispatcher. A data callback is required and only one run may be active.
  bool start(DataCallback data_callback, StatusCallback status_callback = StatusCallback());
  /// Interrupt socket I/O and stop dispatch, allowing shutdown from a callback.
  void stop();
  /// Replace the cached uplink position and wake an accepted session. An empty sentence clears it.
  void updateGgaSentence(const std::string& gga_sentence);
  /// Copy cumulative byte, frame and rejection counters under the client mutex.
  NtripClientCounters getCounters() const;

private:
  struct CallbackItem
  {
    bool is_status = false;
    std::vector<std::uint8_t> data;
    StatusEvent status;
  };

  struct CallbackDispatcherState
  {
    std::mutex mutex;
    std::condition_variable cv;
    std::deque<CallbackItem> queue;
    DataCallback data_callback;
    StatusCallback status_callback;
    bool stopping = false;
    std::thread thread;
  };

  struct TransportState
  {
    int socket_fd = -1;
    SSL_CTX* ssl_ctx = nullptr;
    SSL* ssl = nullptr;
  };

  struct SessionState
  {
    std::vector<std::uint8_t> rtcm_buffer;
    bool uplink_ready = false;
    std::uint64_t queued_gga_generation = 0U;
    std::uint64_t latest_gga_generation = 0U;
    bool first_rtcm_frame_received = false;
    bool stream_active_status_sent = false;
    bool reconnect_state_reset = false;
    FailureCategory last_failure_category = FailureCategory::None;
    std::chrono::steady_clock::time_point last_rtcm_frame_at{};
    std::uint64_t bytes_received = 0U;
    std::uint64_t frames_published = 0U;
    std::string latest_gga_sentence;
  };

  struct ReconnectState
  {
    std::deque<std::chrono::steady_clock::time_point> recent_failure_attempts;
    std::chrono::steady_clock::time_point failure_window_start{};
    bool failure_window_active = false;
    int display_attempts = 0;
    int total_failed_cycles = 0;
    int service_attempts = 0;
    int transport_attempts = 0;
  };

  /// Run caster sessions until stopped or the failed-cycle budget is exhausted.
  void workerLoop();
  /// Try resolved addresses with optional TLS and return the connected descriptor or -1.
  int connectToCaster();
  /// Configure trust and optional client identity, then negotiate TLS on the connected socket.
  bool configureTlsForSocket(int socket_fd);
  /// Transfer socket and TLS ownership out of the active state while holding the client mutex.
  TransportState detachActiveTransportLocked();
  /// Release detached TLS resources and close the socket outside the client lock.
  void cleanupDetachedTransport(TransportState transport);
  /// Send the HTTP mountpoint request and classify a failed write as a transport error.
  bool sendRequest(int socket_fd);
  /// Classify the caster reply, enable accepted uplinks and parse any RTCM bytes read with the headers.
  bool readResponseHeaders(int socket_fd, std::string& headers);
  /// Service GGA updates and RTCM input with separate deadlines for startup and an active stream.
  bool streamData(int socket_fd);
  /// Wait for a retry interval in seconds, returning false if shutdown interrupts the wait.
  bool sleepForSeconds(double seconds) const;
  /// Lazily create a nonblocking pipe for interrupting the worker's socket wait.
  bool ensureWakePipe();
  /// Release both wake pipe descriptors and clear their stored handles.
  void closeWakePipe();
  /// Signal pending work without blocking the caller on socket I/O.
  void notifyWorker();
  /// Consume accumulated notifications so the next socket wait can block.
  void drainWakePipe();
  /// Launch a dedicated thread to deliver queued data and status events in order.
  void startCallbackDispatcher(DataCallback data_callback, StatusCallback status_callback);
  /// Request dispatcher shutdown and join it unless called from the dispatcher itself.
  void stopCallbackDispatcher();
  /// Drain callbacks outside the queue lock and isolate exceptions thrown by client code.
  static void callbackLoop(std::shared_ptr<CallbackDispatcherState> dispatcher);
  /// Check whether OpenSSL already holds decrypted data for this socket.
  bool hasPendingTlsReadData(int socket_fd) const;
  /// Send a pending position and report whether the queued generation changed during the send.
  bool sendQueuedGgaIfNeeded(int socket_fd);
  /// Read from TLS or TCP. Return zero for EOF, -2 for timeout and -1 for other failures.
  ssize_t readSome(int socket_fd, void* buffer, std::size_t buffer_size);
  /// Write a possibly partial TLS or TCP payload and return the byte count or -1.
  ssize_t writeSome(int socket_fd, const void* buffer, std::size_t buffer_size);
  /// Send the latest nonempty sentence, clearing only a matching queued generation.
  bool sendCurrentGga(int socket_fd);
  /// Account for incoming data and retain the newest bytes within the parser buffer limit.
  void processRtcmBytes(const std::uint8_t* data, std::size_t size);
  /// Queue complete RTCM frames and report stream recovery on the first valid frame.
  bool dispatchRtcmFrames();
  /// Extract one CRC-verified frame, skipping corrupt bytes and retaining incomplete input.
  bool extractRtcmFrame(std::vector<std::uint8_t>& frame);
  /// Calculate the RTCM CRC-24Q over the header and payload bytes.
  std::uint32_t computeRtcmChecksum(const std::uint8_t* data, std::size_t size) const;
  /// Track service failures in the adaptive burst and prolonged-outage windows.
  void recordFailureAttempt();
  /// Clear the adaptive failure history after a valid frame.
  void resetFailureTracking();
  /// Reset session counters and framing under lock while retaining the latest GGA position.
  void resetSessionStateLocked();
  /// Return the stricter delay in seconds from burst limits and prolonged service failure.
  double computeAdaptiveMinimumDelaySec() const;
  /// Retry partial writes until all bytes are sent, the client stops or the transport fails.
  bool sendRaw(int socket_fd, const std::string& bytes);
  /// Compute the service retry delay in seconds, applying jitter after the exponential cap.
  double computeBackoffDelaySec(int attempt_number) const;
  /// Compute the independently configured transport retry delay in seconds with jitter.
  double computeTransportBackoffDelaySec(int attempt_number) const;
  /// Wait for queue space and transfer a complete frame to the running dispatcher.
  void enqueueDataCallback(std::vector<std::uint8_t> data) const;
  /// Enqueue a status event in delivery order when a status callback is active.
  void setStatus(StatusCode code, const std::string& status) const;

  NtripClientConfig config_;
  mutable std::mutex lifecycle_mutex_;
  mutable std::mutex mutex_;
  std::thread worker_thread_;
  std::atomic<bool> running_{false};
  NtripClientCounters counters_;
  TransportState transport_;
  SessionState session_;
  ReconnectState reconnect_;
  std::shared_ptr<CallbackDispatcherState> callback_dispatcher_;
  int wake_pipe_read_fd_{-1};
  int wake_pipe_write_fd_{-1};
};

}  // namespace ros_ntrip_client
