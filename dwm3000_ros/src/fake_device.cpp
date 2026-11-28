#include "dwm3000_ros/fake_device.hpp"

#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <utility>

#include "dwm3000_ros/wire.hpp"

namespace dwm3000 {

namespace {
// The module clock does not start at zero, as that of a module that has run
// for some time.
constexpr std::uint64_t kBootOffsetUs = 123'456'789;
constexpr double kSpeedOfLight = 299702547.0;
constexpr double kTimeUnit = 1.0 / 499.2e6 / 128.0;
}  // namespace

FakeDevice::FakeDevice(Options opts)
    : opts_(std::move(opts)),
      rng_(opts_.seed),
      boot_(std::chrono::steady_clock::now()) {
  master_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (master_ < 0 || ::grantpt(master_) != 0 || ::unlockpt(master_) != 0) {
    throw std::runtime_error(std::string("pseudo-terminal: ") +
                             std::strerror(errno));
  }
  const std::string pts = ::ptsname(master_);

  // This descriptor keeps the terminal in raw mode before the driver opens
  // it; without it the terminal would echo the first frames.
  slave_ = ::open(pts.c_str(), O_RDWR | O_NOCTTY);
  termios tio{};
  if (slave_ < 0 || ::tcgetattr(slave_, &tio) != 0) {
    throw std::runtime_error("open " + pts + ": " + std::strerror(errno));
  }
  ::cfmakeraw(&tio);
  ::tcsetattr(slave_, TCSANOW, &tio);

  path_ = pts;
  if (!opts_.link.empty()) {
    ::unlink(opts_.link.c_str());
    if (::symlink(pts.c_str(), opts_.link.c_str()) != 0) {
      throw std::runtime_error("link " + opts_.link + ": " +
                               std::strerror(errno));
    }
    path_ = opts_.link;
  }
  thread_ = std::thread([this] { run(); });
}

FakeDevice::~FakeDevice() {
  stop_ = true;
  thread_.join();
  if (!opts_.link.empty()) {
    ::unlink(opts_.link.c_str());
  }
  ::close(slave_);
  ::close(master_);
}

std::uint64_t FakeDevice::nowUs() const {
  return kBootOffsetUs +
         static_cast<std::uint64_t>(
             std::chrono::duration_cast<std::chrono::microseconds>(
                 std::chrono::steady_clock::now() - boot_)
                 .count());
}

void FakeDevice::writeFrame(std::vector<std::uint8_t> frame) {
  if (paused_) {
    return;
  }
  if (std::bernoulli_distribution(opts_.corrupt_prob)(rng_)) {
    std::uniform_int_distribution<std::size_t> at(1, frame.size() - 2);
    frame[at(rng_)] ^= 0x5A;
  }
  // The terminal discards the frame if the driver does not read.
  (void)!::write(master_, frame.data(), frame.size());
}

void FakeDevice::sendStatus() {
  Status status;
  status.address = opts_.address;
  status.firmware_version = 1;
  status.radio_ok = true;
  status.tx_antenna_delay = 16385;
  status.rx_antenna_delay = 16385;
  status.ranges_ok = ranges_ok_;
  status.ranges_failed = ranges_failed_;
  status.send_time_us = nowUs();
  writeFrame(EncodeFrame(status));
}

void FakeDevice::answer(std::uint32_t request_id, std::uint16_t responder,
                        bool double_sided) {
  ++requests_;
  if (std::bernoulli_distribution(opts_.silent_prob)(rng_)) {
    return;
  }
  RangeReport report;
  report.request_id = request_id;
  report.initiator_address = opts_.address;
  report.responder_address = responder;
  report.double_sided = double_sided;
  report.measure_time_us = nowUs();

  if (std::bernoulli_distribution(opts_.fail_prob)(rng_)) {
    report.status = RangeStatus::kNoResponse;
    ++ranges_failed_;
  } else {
    report.status = RangeStatus::kOk;
    report.range = opts_.range(responder) +
                   opts_.sigma * std::normal_distribution<double>()(rng_);
    const auto tof =
        static_cast<std::uint32_t>(report.range / kSpeedOfLight / kTimeUnit);
    report.reply1 = 127'795'200;  // 2 ms
    report.round1 = report.reply1 + 2 * tof;
    if (double_sided) {
      report.reply2 = report.reply1;
      report.round2 = report.round1;
    }
    report.cir_power = 4000;
    report.accum_count = 120;
    report.first_path_amp1 = 9000;
    report.first_path_amp2 = 12000;
    report.first_path_amp3 = 10000;
    report.dgc_decision = 2;
    ++ranges_ok_;
  }

  std::this_thread::sleep_for(std::chrono::duration<double>(opts_.latency));
  report.send_time_us = nowUs();
  writeFrame(EncodeFrame(report));
}

void FakeDevice::run() {
  Deframer deframer;
  std::array<std::uint8_t, 256> buf;
  const auto period = std::chrono::duration<double>(opts_.status_period);
  auto next_status = std::chrono::steady_clock::now();

  while (!stop_) {
    if (std::chrono::steady_clock::now() >= next_status) {
      sendStatus();
      next_status +=
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              period);
    }
    pollfd pfd{master_, POLLIN, 0};
    if (::poll(&pfd, 1, 5) <= 0 || (pfd.revents & POLLIN) == 0) {
      continue;
    }
    const ssize_t n = ::read(master_, buf.data(), buf.size());
    if (n <= 0) {
      continue;
    }
    deframer.feed(
        {buf.data(), static_cast<std::size_t>(n)}, [this](const Frame& frame) {
          if (frame.type !=
              static_cast<std::uint8_t>(FrameType::kRangeRequest)) {
            return;
          }
          if (const auto req = DecodeRangeRequest(frame.payload)) {
            answer(req->request_id, req->responder_address, req->double_sided);
          }
        });
  }
}

}  // namespace dwm3000
