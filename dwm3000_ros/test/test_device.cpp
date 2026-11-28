#include <gtest/gtest.h>

#include <unistd.h>

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "dwm3000_ros/device.hpp"
#include "dwm3000_ros/fake_device.hpp"

namespace {

using namespace std::chrono_literals;
using dwm3000::Device;
using dwm3000::FakeDevice;
using dwm3000::FrameType;
using dwm3000::RangeReport;
using dwm3000::RangeStatus;
using dwm3000::Status;

// Collects the frames and the link changes of one Device.
struct Recorder {
  std::mutex mutex;
  std::condition_variable cv;
  std::vector<RangeReport> reports;
  std::vector<Status> statuses;
  int ups = 0;
  int downs = 0;

  Device::Callbacks callbacks() {
    Device::Callbacks cbs;
    cbs.now_ns = [] {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
                 std::chrono::steady_clock::now().time_since_epoch())
          .count();
    };
    cbs.on_frame = [this](const dwm3000::Frame& frame, std::int64_t) {
      const std::lock_guard lock(mutex);
      if (frame.type == static_cast<std::uint8_t>(FrameType::kStatus)) {
        const auto status = dwm3000::DecodeStatus(frame.payload);
        ASSERT_TRUE(status);
        statuses.push_back(*status);
      } else if (frame.type ==
                 static_cast<std::uint8_t>(FrameType::kRangeReport)) {
        const auto report = dwm3000::DecodeRangeReport(frame.payload);
        ASSERT_TRUE(report);
        reports.push_back(*report);
      }
      cv.notify_all();
    };
    cbs.on_link = [this](bool up, const std::string&) {
      const std::lock_guard lock(mutex);
      ++(up ? ups : downs);
      cv.notify_all();
    };
    return cbs;
  }

  template <class Pred>
  bool waitFor(Pred pred, std::chrono::milliseconds timeout = 3000ms) {
    std::unique_lock lock(mutex);
    return cv.wait_for(lock, timeout, pred);
  }
};

std::string LinkPath(const char* name) {
  return "/tmp/dwm3000_test_" + std::to_string(::getpid()) + "_" + name;
}

bool Request(Device& device, std::uint32_t id, std::uint16_t responder) {
  return device.send(
      dwm3000::EncodeFrame(dwm3000::RangeRequest{id, responder, true}));
}

TEST(Device, ReceivesStatusAndAnswersToRequests) {
  FakeDevice::Options fake_opts;
  fake_opts.address = 0x11;
  fake_opts.status_period = 0.05;
  fake_opts.range = [](std::uint16_t responder) { return responder * 0.1; };
  FakeDevice fake(fake_opts);

  Recorder rec;
  Device device({fake.path(), 115200, 0.05}, rec.callbacks());
  ASSERT_TRUE(rec.waitFor([&] { return !rec.statuses.empty(); }));
  EXPECT_EQ(rec.statuses[0].address, 0x11u);
  EXPECT_TRUE(device.connected());

  for (std::uint32_t id = 1; id <= 20; ++id) {
    ASSERT_TRUE(Request(device, id, 0x20));
    ASSERT_TRUE(rec.waitFor([&] { return rec.reports.size() == id; }));
  }
  const std::lock_guard lock(rec.mutex);
  for (std::uint32_t id = 1; id <= 20; ++id) {
    const auto& report = rec.reports[id - 1];
    EXPECT_EQ(report.request_id, id);
    EXPECT_EQ(report.status, RangeStatus::kOk);
    EXPECT_EQ(report.initiator_address, 0x11u);
    EXPECT_EQ(report.responder_address, 0x20u);
    EXPECT_DOUBLE_EQ(report.range, 3.2);
    EXPECT_GE(report.send_time_us, report.measure_time_us);
  }
  EXPECT_EQ(device.bad_frames(), 0u);
}

TEST(Device, DamagedFramesAreCountedAndNotDelivered) {
  FakeDevice::Options fake_opts;
  fake_opts.status_period = 10.0;
  fake_opts.corrupt_prob = 0.5;
  fake_opts.latency = 0.0;
  fake_opts.range = [](std::uint16_t) { return 7.25; };
  FakeDevice fake(fake_opts);

  Recorder rec;
  Device device({fake.path(), 115200, 0.05}, rec.callbacks());
  ASSERT_TRUE(rec.waitFor([&] { return rec.ups == 1; }));
  for (std::uint32_t id = 1; id <= 200; ++id) {
    ASSERT_TRUE(Request(device, id, 0x20));
    std::this_thread::sleep_for(2ms);
  }
  std::this_thread::sleep_for(100ms);

  const std::lock_guard lock(rec.mutex);
  EXPECT_GT(rec.reports.size(), 50u);
  EXPECT_GT(device.bad_frames(), 50u);
  EXPECT_LE(rec.reports.size() + device.bad_frames(), 202u);
  for (const auto& report : rec.reports) {
    EXPECT_DOUBLE_EQ(report.range, 7.25);
  }
}

TEST(Device, ConnectsWhenThePortAppearsAndAgainAfterItIsRemoved) {
  const std::string link = LinkPath("reconnect");
  Recorder rec;
  Device device({link, 115200, 0.05}, rec.callbacks());
  ASSERT_TRUE(rec.waitFor([&] { return rec.downs >= 1; }));
  EXPECT_FALSE(device.connected());
  EXPECT_FALSE(Request(device, 1, 0x20));

  FakeDevice::Options fake_opts;
  fake_opts.link = link;
  fake_opts.status_period = 0.05;
  for (int round = 1; round <= 3; ++round) {
    {
      FakeDevice fake(fake_opts);
      ASSERT_TRUE(rec.waitFor([&] { return rec.ups == round; }));
      const std::size_t before = [&] {
        const std::lock_guard lock(rec.mutex);
        return rec.reports.size();
      }();
      ASSERT_TRUE(Request(device, 100 + round, 0x20));
      ASSERT_TRUE(rec.waitFor([&] { return rec.reports.size() > before; }));
    }
    ASSERT_TRUE(rec.waitFor([&] { return rec.downs == round + 1; }));
    EXPECT_FALSE(device.connected());
  }
  EXPECT_EQ(device.connections(), 3u);
}

TEST(Device, SecondOpenOfThePortIsRefused) {
  FakeDevice fake(FakeDevice::Options{});
  dwm3000::SerialPort first;
  dwm3000::SerialPort second;
  EXPECT_EQ(first.open(fake.path(), 115200), "");
  EXPECT_NE(second.open(fake.path(), 115200), "");
  EXPECT_NE(first.open(fake.path(), 12345), "");
}

}  // namespace
