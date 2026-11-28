#ifndef DWM3000_ROS_FAKE_DEVICE_HPP_
#define DWM3000_ROS_FAKE_DEVICE_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace dwm3000 {

// A software UWB module on a pseudo-terminal.
//
// The object speaks the serial protocol of the firmware, thus the driver can
// run without hardware. Open `path()` as the serial port of the driver.
class FakeDevice {
 public:
  struct Options {
    std::uint16_t address = 0x10;
    // Distance [m] to a responder address.
    std::function<double(std::uint16_t)> range = [](std::uint16_t) {
      return 5.0;
    };
    // Standard deviation of the noise on the distance [m].
    double sigma = 0.0;
    // Probability that an exchange fails and reports RANGE_NO_RESPONSE.
    double fail_prob = 0.0;
    // Probability that one byte of a frame is damaged.
    double corrupt_prob = 0.0;
    // Probability that the module does not answer a request.
    double silent_prob = 0.0;
    // Time between two status frames [s].
    double status_period = 1.0;
    // Time from a request to its report [s].
    double latency = 0.004;
    // If not empty, a symbolic link to the pseudo-terminal at this path.
    std::string link;
    std::uint32_t seed = 1;
  };

  explicit FakeDevice(Options opts);
  ~FakeDevice();

  FakeDevice(const FakeDevice&) = delete;
  FakeDevice& operator=(const FakeDevice&) = delete;

  // The path that the driver opens: the link, or the pseudo-terminal.
  [[nodiscard]] const std::string& path() const { return path_; }

  [[nodiscard]] std::uint64_t requests() const { return requests_; }

  // A paused module sends nothing, as a module that lost its power.
  void pause(bool paused) { paused_ = paused; }

 private:
  void run();
  void sendStatus();
  void answer(std::uint32_t request_id, std::uint16_t responder,
              bool double_sided);
  void writeFrame(std::vector<std::uint8_t> frame);
  [[nodiscard]] std::uint64_t nowUs() const;

  Options opts_;
  std::string path_;
  int master_ = -1;
  int slave_ = -1;
  std::mt19937 rng_;
  std::chrono::steady_clock::time_point boot_;
  std::uint32_t ranges_ok_ = 0;
  std::uint32_t ranges_failed_ = 0;
  std::atomic<std::uint64_t> requests_{0};
  std::atomic<bool> paused_{false};
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace dwm3000

#endif  // DWM3000_ROS_FAKE_DEVICE_HPP_
