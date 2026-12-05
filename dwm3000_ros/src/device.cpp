#include "dwm3000_ros/device.hpp"

#include <array>
#include <chrono>
#include <utility>

namespace dwm3000 {

namespace {
constexpr int kReadTimeoutMs = 100;
}

Device::Device(Options opts, Callbacks cbs)
    : opts_(std::move(opts)),
      cbs_(std::move(cbs)),
      thread_([this] { run(); }) {}

Device::~Device() { stop(); }

void Device::stop() {
  {
    const std::lock_guard lock(stop_mutex_);
    stop_ = true;
  }
  stop_cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

bool Device::send(std::span<const std::uint8_t> frame) {
  const std::lock_guard lock(port_mutex_);
  return port_.isOpen() && port_.write(frame);
}

void Device::run() {
  Deframer deframer;
  std::array<std::uint8_t, 512> buf;
  // One report for each loss of the link, not one for each try to open.
  bool down_reported = false;

  const auto stopped = [this] {
    const std::lock_guard lock(stop_mutex_);
    return stop_;
  };

  const auto wait = [this] {
    std::unique_lock lock(stop_mutex_);
    stop_cv_.wait_for(lock,
                      std::chrono::duration<double>(opts_.reconnect_period),
                      [this] { return stop_; });
  };

  while (!stopped()) {
    if (!port_.isOpen()) {
      std::string error;
      {
        const std::lock_guard lock(port_mutex_);
        error = port_.open(opts_.port, opts_.baud);
      }
      if (!error.empty()) {
        if (!down_reported) {
          cbs_.on_link(false, error);
          down_reported = true;
        }
        wait();
        continue;
      }
      down_reported = false;
      deframer.reset();
      ++connections_;
      connected_ = true;
      cbs_.on_link(true, {});
    }

    const ssize_t n = port_.read(buf, kReadTimeoutMs);
    if (n < 0) {
      {
        const std::lock_guard lock(port_mutex_);
        port_.close();
      }
      connected_ = false;
      cbs_.on_link(false, "the port failed or was removed");
      down_reported = true;
      // A port that opens and then fails immediately must not make a loop
      // without a pause.
      wait();
      continue;
    }
    if (n > 0) {
      const std::int64_t rx_ns = cbs_.now_ns();
      const std::uint64_t bad_before = deframer.bad_frames();
      deframer.feed({buf.data(), static_cast<std::size_t>(n)},
                    [&](const Frame& frame) { cbs_.on_frame(frame, rx_ns); });
      bad_frames_ += deframer.bad_frames() - bad_before;
    }
  }

  const std::lock_guard lock(port_mutex_);
  port_.close();
  connected_ = false;
}

}  // namespace dwm3000
