#include "dwm3000_ros/wire.hpp"

#include <bit>
#include <cstring>

namespace dwm3000 {

namespace {

constexpr std::size_t kMaxBody = kMaxPayload + 3;

// Appends little-endian values to a payload.
class Writer {
 public:
  template <class T>
  Writer& put(T value) {
    std::uint8_t bytes[sizeof(T)];
    std::memcpy(bytes, &value, sizeof(T));
    data_.insert(data_.end(), bytes, bytes + sizeof(T));
    return *this;
  }
  [[nodiscard]] const std::vector<std::uint8_t>& data() const { return data_; }

 private:
  std::vector<std::uint8_t> data_;
};

// Reads little-endian values from a payload of sufficient length.
class Reader {
 public:
  explicit Reader(std::span<const std::uint8_t> data) : data_(data) {}
  template <class T>
  T get() {
    T value;
    std::memcpy(&value, data_.data() + at_, sizeof(T));
    at_ += sizeof(T);
    return value;
  }

 private:
  std::span<const std::uint8_t> data_;
  std::size_t at_ = 0;
};

static_assert(std::endian::native == std::endian::little,
              "the codec copies little-endian values");

constexpr std::size_t kRangeRequestSize = 7;
constexpr std::size_t kRangeReportSize = 73;
constexpr std::size_t kStatusSize = 37;

// Removes the COBS encoding. Returns the decoded length, or 0 if the input
// is malformed.
std::size_t CobsDecode(std::span<const std::uint8_t> in,
                       std::span<std::uint8_t> out) {
  std::size_t n = 0;
  std::size_t i = 0;
  while (i < in.size()) {
    const std::size_t code = in[i++];
    if (code == 0 || i + code - 1 > in.size() || n + code - 1 > out.size()) {
      return 0;
    }
    std::memcpy(out.data() + n, in.data() + i, code - 1);
    i += code - 1;
    n += code - 1;
    if (code != 0xFF && i < in.size()) {
      if (n == out.size()) {
        return 0;
      }
      out[n++] = 0;
    }
  }
  return n;
}

}  // namespace

std::uint16_t Crc16(std::span<const std::uint8_t> data) {
  std::uint16_t crc = 0xFFFF;
  for (const std::uint8_t byte : data) {
    crc ^= static_cast<std::uint16_t>(byte << 8);
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<std::uint16_t>((crc & 0x8000) != 0 ? (crc << 1) ^ 0x1021
                                                           : crc << 1);
    }
  }
  return crc;
}

std::vector<std::uint8_t> EncodeFrame(FrameType type,
                                      std::span<const std::uint8_t> payload) {
  if (payload.size() > kMaxPayload) {
    return {};
  }
  std::vector<std::uint8_t> body;
  body.reserve(payload.size() + 3);
  body.push_back(static_cast<std::uint8_t>(type));
  body.insert(body.end(), payload.begin(), payload.end());
  const std::uint16_t crc = Crc16(body);
  body.push_back(static_cast<std::uint8_t>(crc & 0xFF));
  body.push_back(static_cast<std::uint8_t>(crc >> 8));

  // COBS: each group starts with the distance to the next zero of the
  // input. The body is shorter than 254 bytes, thus no group is full.
  std::vector<std::uint8_t> frame(body.size() + 3, 0);
  std::size_t code_at = 1;
  std::size_t n = 2;
  for (const std::uint8_t byte : body) {
    if (byte == 0) {
      frame[code_at] = static_cast<std::uint8_t>(n - code_at);
      code_at = n;
    } else {
      frame[n] = byte;
    }
    ++n;
  }
  frame[code_at] = static_cast<std::uint8_t>(n - code_at);
  return frame;
}

std::vector<std::uint8_t> EncodeFrame(const RangeRequest& msg) {
  Writer w;
  w.put(msg.request_id)
      .put(msg.responder_address)
      .put<std::uint8_t>(msg.double_sided ? 1 : 0);
  return EncodeFrame(FrameType::kRangeRequest, w.data());
}

std::vector<std::uint8_t> EncodeFrame(const RangeReport& msg) {
  Writer w;
  w.put(msg.request_id)
      .put(static_cast<std::uint8_t>(msg.status))
      .put<std::uint8_t>(msg.double_sided ? 1 : 0)
      .put(msg.initiator_address)
      .put(msg.responder_address)
      .put(msg.measure_time_us)
      .put(msg.send_time_us)
      .put(msg.range)
      .put(msg.round1)
      .put(msg.reply1)
      .put(msg.round2)
      .put(msg.reply2)
      .put(msg.clock_offset)
      .put(msg.cir_power)
      .put(msg.first_path_amp1)
      .put(msg.first_path_amp2)
      .put(msg.first_path_amp3)
      .put(msg.accum_count)
      .put(msg.dgc_decision);
  return EncodeFrame(FrameType::kRangeReport, w.data());
}

std::vector<std::uint8_t> EncodeFrame(const Status& msg) {
  Writer w;
  w.put(msg.address)
      .put(msg.protocol_version)
      .put<std::uint8_t>(msg.radio_ok ? 1 : 0)
      .put(msg.firmware_version)
      .put(msg.send_time_us)
      .put(msg.tx_antenna_delay)
      .put(msg.rx_antenna_delay)
      .put(msg.polls_answered)
      .put(msg.ranges_ok)
      .put(msg.ranges_failed)
      .put(msg.bad_serial_frames)
      .put(msg.radio_fault);
  return EncodeFrame(FrameType::kStatus, w.data());
}

std::optional<RangeRequest> DecodeRangeRequest(
    std::span<const std::uint8_t> payload) {
  if (payload.size() < kRangeRequestSize) {
    return std::nullopt;
  }
  Reader r(payload);
  RangeRequest msg;
  msg.request_id = r.get<std::uint32_t>();
  msg.responder_address = r.get<std::uint16_t>();
  msg.double_sided = (r.get<std::uint8_t>() & 1) != 0;
  return msg;
}

std::optional<RangeReport> DecodeRangeReport(
    std::span<const std::uint8_t> payload) {
  if (payload.size() < kRangeReportSize) {
    return std::nullopt;
  }
  Reader r(payload);
  RangeReport msg;
  msg.request_id = r.get<std::uint32_t>();
  msg.status = static_cast<RangeStatus>(r.get<std::uint8_t>());
  msg.double_sided = (r.get<std::uint8_t>() & 1) != 0;
  msg.initiator_address = r.get<std::uint16_t>();
  msg.responder_address = r.get<std::uint16_t>();
  msg.measure_time_us = r.get<std::uint64_t>();
  msg.send_time_us = r.get<std::uint64_t>();
  msg.range = r.get<double>();
  msg.round1 = r.get<std::uint32_t>();
  msg.reply1 = r.get<std::uint32_t>();
  msg.round2 = r.get<std::uint32_t>();
  msg.reply2 = r.get<std::uint32_t>();
  msg.clock_offset = r.get<std::int32_t>();
  msg.cir_power = r.get<std::uint32_t>();
  msg.first_path_amp1 = r.get<std::uint32_t>();
  msg.first_path_amp2 = r.get<std::uint32_t>();
  msg.first_path_amp3 = r.get<std::uint32_t>();
  msg.accum_count = r.get<std::uint16_t>();
  msg.dgc_decision = r.get<std::uint8_t>();
  return msg;
}

std::optional<Status> DecodeStatus(std::span<const std::uint8_t> payload) {
  if (payload.size() < kStatusSize) {
    return std::nullopt;
  }
  Reader r(payload);
  Status msg;
  msg.address = r.get<std::uint16_t>();
  msg.protocol_version = r.get<std::uint8_t>();
  msg.radio_ok = (r.get<std::uint8_t>() & 1) != 0;
  msg.firmware_version = r.get<std::uint32_t>();
  msg.send_time_us = r.get<std::uint64_t>();
  msg.tx_antenna_delay = r.get<std::uint16_t>();
  msg.rx_antenna_delay = r.get<std::uint16_t>();
  msg.polls_answered = r.get<std::uint32_t>();
  msg.ranges_ok = r.get<std::uint32_t>();
  msg.ranges_failed = r.get<std::uint32_t>();
  msg.bad_serial_frames = r.get<std::uint32_t>();
  msg.radio_fault = r.get<std::uint8_t>();
  return msg;
}

void Deframer::feed(std::span<const std::uint8_t> data, const Sink& sink) {
  for (const std::uint8_t byte : data) {
    if (byte != 0) {
      if (size_ < buf_.size()) {
        buf_[size_++] = byte;
      } else {
        overflow_ = true;
      }
      continue;
    }
    if (size_ > 0) {
      std::array<std::uint8_t, kMaxBody> body;
      const std::size_t n =
          overflow_ ? 0 : CobsDecode({buf_.data(), size_}, body);
      const bool valid = n >= 3 && Crc16({body.data(), n - 2}) ==
                                       static_cast<std::uint16_t>(
                                           body[n - 2] | (body[n - 1] << 8));
      if (valid) {
        sink({body[0], {body.data() + 1, n - 3}, size_ + 2});
      } else {
        ++bad_frames_;
      }
    }
    size_ = 0;
    overflow_ = false;
  }
}

void Deframer::reset() {
  size_ = 0;
  overflow_ = false;
}

}  // namespace dwm3000
