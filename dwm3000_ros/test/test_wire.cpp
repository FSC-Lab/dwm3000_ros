#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "dwm3000_ros/wire.hpp"

namespace {

using Bytes = std::vector<std::uint8_t>;
using dwm3000::Deframer;
using dwm3000::FrameType;
using dwm3000::RangeReport;
using dwm3000::RangeRequest;
using dwm3000::RangeStatus;
using dwm3000::Status;

struct Received {
  std::uint8_t type;
  Bytes payload;
};

std::vector<Received> Feed(Deframer& deframer, const Bytes& data,
                           std::size_t chunk) {
  std::vector<Received> out;
  for (std::size_t i = 0; i < data.size(); i += chunk) {
    const std::size_t n = std::min(chunk, data.size() - i);
    deframer.feed({data.data() + i, n}, [&](const dwm3000::Frame& f) {
      out.push_back({f.type, Bytes(f.payload.begin(), f.payload.end())});
    });
  }
  return out;
}

Bytes Raw(std::uint8_t type, const Bytes& payload) {
  return dwm3000::EncodeFrame(static_cast<FrameType>(type), payload);
}

// The messages of protocol/golden_frames.txt. firmware/uwb-twr has the same
// messages in its tests; the two sides must give the same bytes.
RangeRequest GoldenRequest() { return {0x01020304, 0x0021, true}; }

RangeReport GoldenReport() {
  RangeReport m;
  m.request_id = 0xA1B2C3D4;
  m.status = RangeStatus::kNoReport;
  m.double_sided = true;
  m.initiator_address = 0x0010;
  m.responder_address = 0x0021;
  m.measure_time_us = 0x0102030405060708;
  m.send_time_us = 0x1112131415161718;
  m.range = -12.345;
  m.round1 = 0x21222324;
  m.reply1 = 0x31323334;
  m.round2 = 0x41424344;
  m.reply2 = 0x51525354;
  m.clock_offset = -1234;
  m.cir_power = 0x61626364;
  m.first_path_amp1 = 0x71727374;
  m.first_path_amp2 = 0x81828384;
  m.first_path_amp3 = 0x91929394;
  m.accum_count = 0x0A0B;
  m.dgc_decision = 6;
  return m;
}

Status GoldenStatus() {
  Status m;
  m.address = 0x0010;
  m.protocol_version = 1;
  m.radio_ok = true;
  m.firmware_version = 0x00010203;
  m.send_time_us = 0x2122232425262728;
  m.tx_antenna_delay = 16385;
  m.rx_antenna_delay = 16390;
  m.polls_answered = 1;
  m.ranges_ok = 2;
  m.ranges_failed = 3;
  m.bad_serial_frames = 4;
  m.radio_fault = 2;
  return m;
}

std::string Hex(const Bytes& data) {
  std::string out;
  for (const std::uint8_t byte : data) {
    char text[3];
    std::snprintf(text, sizeof text, "%02x", byte);
    out += text;
  }
  return out;
}

Bytes Unhex(const std::string& text) {
  Bytes out;
  for (std::size_t i = 0; i + 1 < text.size(); i += 2) {
    out.push_back(
        static_cast<std::uint8_t>(std::stoul(text.substr(i, 2), nullptr, 16)));
  }
  return out;
}

std::map<std::string, std::string> Golden() {
  std::map<std::string, std::string> out;
  std::ifstream file(GOLDEN_FRAMES);
  std::string name;
  std::string hex;
  while (file >> name >> hex) {
    out[name] = hex;
  }
  return out;
}

TEST(Wire, CrcMatchesTheStandardCheckValue) {
  const Bytes text = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(dwm3000::Crc16(text), 0x29B1);
}

TEST(Wire, FrameHasNoZeroBetweenTheDelimiters) {
  const Bytes frame = Raw(2, {0, 0, 1, 0, 255, 0});
  ASSERT_GE(frame.size(), 4u);
  EXPECT_EQ(frame.front(), 0);
  EXPECT_EQ(frame.back(), 0);
  EXPECT_EQ(std::count(frame.begin(), frame.end(), 0), 2);
}

TEST(Wire, RoundTripOfAllPayloadLengths) {
  Deframer deframer;
  for (std::size_t len = 0; len <= dwm3000::kMaxPayload; ++len) {
    Bytes payload(len);
    for (std::size_t i = 0; i < len; ++i) {
      payload[i] = static_cast<std::uint8_t>((i * 7 + len) % 5 == 0 ? 0 : i);
    }
    const auto got = Feed(deframer, Raw(3, payload), 1000);
    ASSERT_EQ(got.size(), 1u) << "length " << len;
    EXPECT_EQ(got[0].type, 3);
    EXPECT_EQ(got[0].payload, payload);
  }
  EXPECT_EQ(deframer.bad_frames(), 0u);
  EXPECT_TRUE(Raw(1, Bytes(dwm3000::kMaxPayload + 1, 1)).empty());
}

TEST(Wire, GoldenFramesEncodeToTheSameBytes) {
  const auto golden = Golden();
  ASSERT_EQ(golden.size(), 4u) << GOLDEN_FRAMES;
  EXPECT_EQ(Hex(dwm3000::EncodeFrame(GoldenRequest())), golden.at("request"));
  EXPECT_EQ(Hex(dwm3000::EncodeFrame(GoldenReport())), golden.at("report"));
  EXPECT_EQ(Hex(dwm3000::EncodeFrame(RangeReport{})), golden.at("report_zero"));
  EXPECT_EQ(Hex(dwm3000::EncodeFrame(GoldenStatus())), golden.at("status"));
}

TEST(Wire, GoldenFramesDecodeToTheSameMessages) {
  const auto golden = Golden();
  ASSERT_EQ(golden.size(), 4u) << GOLDEN_FRAMES;
  Deframer deframer;
  auto got = Feed(deframer, Unhex(golden.at("request")), 3);
  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].type, 1);
  EXPECT_EQ(dwm3000::DecodeRangeRequest(got[0].payload), GoldenRequest());

  got = Feed(deframer, Unhex(golden.at("report")), 3);
  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].type, 2);
  EXPECT_EQ(dwm3000::DecodeRangeReport(got[0].payload), GoldenReport());

  got = Feed(deframer, Unhex(golden.at("report_zero")), 3);
  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(dwm3000::DecodeRangeReport(got[0].payload), RangeReport{});

  got = Feed(deframer, Unhex(golden.at("status")), 3);
  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].type, 3);
  EXPECT_EQ(dwm3000::DecodeStatus(got[0].payload), GoldenStatus());
}

TEST(Wire, ShortPayloadIsRefusedAndLongPayloadIsAccepted) {
  Deframer deframer;
  auto got = Feed(deframer, dwm3000::EncodeFrame(GoldenReport()), 1000);
  ASSERT_EQ(got.size(), 1u);
  Bytes payload = got[0].payload;

  Bytes shorter(payload.begin(), payload.end() - 1);
  EXPECT_FALSE(dwm3000::DecodeRangeReport(shorter));
  // A newer module can add fields after the known fields.
  Bytes longer = payload;
  longer.insert(longer.end(), {1, 2, 3, 4});
  EXPECT_EQ(dwm3000::DecodeRangeReport(longer), GoldenReport());

  EXPECT_FALSE(dwm3000::DecodeStatus(Bytes(36)));
  EXPECT_TRUE(dwm3000::DecodeStatus(Bytes(37)));
  EXPECT_FALSE(dwm3000::DecodeRangeRequest(Bytes(6)));
  EXPECT_TRUE(dwm3000::DecodeRangeRequest(Bytes(7)));
}

TEST(Deframer, FramesSplitAndJoinedInAnyWay) {
  Bytes stream;
  for (std::uint8_t k = 0; k < 5; ++k) {
    const Bytes frame = Raw(k, {k, 0, k});
    stream.insert(stream.end(), frame.begin(), frame.end());
  }
  for (const std::size_t chunk : {1u, 2u, 3u, 7u, 1000u}) {
    Deframer deframer;
    const auto got = Feed(deframer, stream, chunk);
    ASSERT_EQ(got.size(), 5u) << "chunk " << chunk;
    for (std::uint8_t k = 0; k < 5; ++k) {
      EXPECT_EQ(got[k].type, k);
      EXPECT_EQ(got[k].payload, (Bytes{k, 0, k}));
    }
    EXPECT_EQ(deframer.bad_frames(), 0u);
  }
}

TEST(Deframer, EachDamagedByteIsDetected) {
  const Bytes good = dwm3000::EncodeFrame(GoldenReport());
  for (std::size_t i = 1; i + 1 < good.size(); ++i) {
    for (const std::uint8_t flip : {0x01, 0x80, 0xFF}) {
      Bytes bad = good;
      bad[i] ^= flip;
      Deframer deframer;
      EXPECT_TRUE(Feed(deframer, bad, 1000).empty()) << "byte " << i;
      EXPECT_GE(deframer.bad_frames(), 1u);
    }
  }
}

TEST(Deframer, RecoversAfterNoiseAndAfterALongRun) {
  Deframer deframer;
  Bytes stream = {'r', 's', 't', ':', '0', 'x', '1', '\r', '\n'};
  stream.insert(stream.end(), 1000, 0x55);
  const Bytes frame = Raw(2, {1, 2, 3});
  stream.insert(stream.end(), frame.begin(), frame.end());
  const auto got = Feed(deframer, stream, 64);
  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].payload, (Bytes{1, 2, 3}));
  EXPECT_EQ(deframer.bad_frames(), 1u);
}

TEST(Deframer, FrameCutByAResetIsDiscarded) {
  Deframer deframer;
  const Bytes frame = Raw(2, {1, 2, 3});
  const Bytes head(frame.begin(), frame.begin() + 4);
  EXPECT_TRUE(Feed(deframer, head, 1000).empty());
  deframer.reset();
  EXPECT_EQ(Feed(deframer, frame, 1000).size(), 1u);
  EXPECT_EQ(deframer.bad_frames(), 0u);
}

}  // namespace
