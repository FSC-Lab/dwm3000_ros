#ifndef DWM3000_ROS_WIRE_HPP_
#define DWM3000_ROS_WIRE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

// The serial protocol between a UWB module and its host computer.
// docs/wire_protocol.md is the specification; firmware/uwb-twr is the
// implementation of the module side.
namespace dwm3000 {

inline constexpr std::uint8_t kProtocolVersion = 1;
inline constexpr std::size_t kMaxPayload = 200;
// Type, payload and CRC after the COBS encoding.
inline constexpr std::size_t kMaxEncoded = kMaxPayload + 4;

enum class FrameType : std::uint8_t {
  kRangeRequest = 1,
  kRangeReport = 2,
  kStatus = 3,
};

enum class RangeStatus : std::uint8_t {
  kOk = 0,
  kNoResponse = 1,  // The responder did not answer the poll.
  kRxError = 2,     // The radio reported a receive error.
  kBadFrame = 3,    // A frame came, but not the expected one.
  kTxLate = 4,      // The delayed transmission missed its start time.
  kNoReport = 5,    // The responder did not send the last frame.
};
inline constexpr std::size_t kNumRangeStatus = 6;

// Host to module: do one ranging exchange with one responder.
struct RangeRequest {
  std::uint32_t request_id = 0;
  std::uint16_t responder_address = 0;
  bool double_sided = false;

  bool operator==(const RangeRequest&) const = default;
};

// Module to host: the result of one RangeRequest.
struct RangeReport {
  std::uint32_t request_id = 0;
  RangeStatus status = RangeStatus::kOk;
  bool double_sided = false;
  std::uint16_t initiator_address = 0;
  std::uint16_t responder_address = 0;
  // Module clock [us since boot] at the reception of the response frame.
  std::uint64_t measure_time_us = 0;
  // Module clock [us since boot] immediately before the frame goes to the
  // UART.
  std::uint64_t send_time_us = 0;
  // Distance [m] from the time of flight, with the antenna delays of the
  // two modules applied.
  double range = 0.0;
  // Intervals [DW3000 time units, 1 / (128 * 499.2e6) s].
  std::uint32_t round1 = 0;  // Initiator: poll sent to response received.
  std::uint32_t reply1 = 0;  // Responder: poll received to response sent.
  std::uint32_t round2 = 0;  // Responder: response sent to final received.
  std::uint32_t reply2 = 0;  // Initiator: response received to final sent.
  // Clock offset of the responder as the radio reports it [2^-26].
  std::int32_t clock_offset = 0;
  // Receiver diagnostics of the last frame of the exchange (raw registers).
  std::uint32_t cir_power = 0;
  std::uint32_t first_path_amp1 = 0;
  std::uint32_t first_path_amp2 = 0;
  std::uint32_t first_path_amp3 = 0;
  std::uint16_t accum_count = 0;
  std::uint8_t dgc_decision = 0;

  bool operator==(const RangeReport&) const = default;
};

// Module to host: sent after boot and then one time each second.
struct Status {
  std::uint16_t address = 0;
  std::uint8_t protocol_version = kProtocolVersion;
  bool radio_ok = false;
  std::uint32_t firmware_version = 0;
  std::uint64_t send_time_us = 0;
  std::uint16_t tx_antenna_delay = 0;
  std::uint16_t rx_antenna_delay = 0;
  std::uint32_t polls_answered = 0;
  std::uint32_t ranges_ok = 0;
  std::uint32_t ranges_failed = 0;
  std::uint32_t bad_serial_frames = 0;
  // Why the radio does not operate: 0 no fault, 1 the chip did not answer,
  // 2 its configuration failed, 3 an access failed after the set-up.
  std::uint8_t radio_fault = 0;

  bool operator==(const Status&) const = default;
};

// CRC-16/CCITT-FALSE.
std::uint16_t Crc16(std::span<const std::uint8_t> data);

// Makes a full frame, delimiters included. Returns an empty vector if the
// payload is longer than kMaxPayload.
std::vector<std::uint8_t> EncodeFrame(FrameType type,
                                      std::span<const std::uint8_t> payload);
std::vector<std::uint8_t> EncodeFrame(const RangeRequest& msg);
std::vector<std::uint8_t> EncodeFrame(const RangeReport& msg);
std::vector<std::uint8_t> EncodeFrame(const Status& msg);

// Read the payload of a frame. A payload that is too short gives no value;
// bytes after the known fields are ignored.
std::optional<RangeRequest> DecodeRangeRequest(
    std::span<const std::uint8_t> payload);
std::optional<RangeReport> DecodeRangeReport(
    std::span<const std::uint8_t> payload);
std::optional<Status> DecodeStatus(std::span<const std::uint8_t> payload);

// One frame of the serial link after the removal of the framing.
struct Frame {
  std::uint8_t type;
  std::span<const std::uint8_t> payload;
  // Length of the frame on the wire, delimiters included.
  std::size_t wire_size;
};

// Finds the frames in a stream of bytes from the serial port.
//
// The input can come in pieces of any length. Bytes that are not a valid
// frame (noise, boot messages, a frame cut by a reconnection) are counted and
// discarded.
class Deframer {
 public:
  using Sink = std::function<void(const Frame&)>;

  // Consumes `data` and calls `sink` one time for each valid frame. The
  // payload of the frame is valid only during the call.
  void feed(std::span<const std::uint8_t> data, const Sink& sink);

  // Discards a frame that is not complete.
  void reset();

  [[nodiscard]] std::uint64_t bad_frames() const { return bad_frames_; }

 private:
  std::array<std::uint8_t, kMaxEncoded> buf_{};
  std::size_t size_ = 0;
  bool overflow_ = false;
  std::uint64_t bad_frames_ = 0;
};

}  // namespace dwm3000

#endif  // DWM3000_ROS_WIRE_HPP_
