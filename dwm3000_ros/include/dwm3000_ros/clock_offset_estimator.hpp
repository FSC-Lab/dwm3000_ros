#ifndef DWM3000_ROS_CLOCK_OFFSET_ESTIMATOR_HPP_
#define DWM3000_ROS_CLOCK_OFFSET_ESTIMATOR_HPP_

#include <algorithm>
#include <cstdint>

namespace dwm3000 {

// Estimates the offset between the clock of a module and the clock of the
// host from the send time and the arrival time of each frame.
//
// The transport only adds delay, thus the smallest difference (arrival minus
// send) is the best estimate of the offset. The estimate increases at the
// largest drift rate of the two clocks and decreases immediately to a smaller
// sample. A constant transport delay stays in the estimate.
class ClockOffsetEstimator {
 public:
  struct Options {
    // Largest relative drift between the two clocks.
    double max_drift = 200e-6;
    // Number of samples before the estimate is used.
    int min_samples = 20;
    // A sample that is larger than the estimate by this value [ns] is a
    // possible step of the host clock.
    std::int64_t step_threshold_ns = 100'000'000;
    // Number of such samples in sequence that restarts the estimate.
    int step_samples = 10;
  };

  ClockOffsetEstimator() = default;
  explicit ClockOffsetEstimator(const Options& opts) : opts_(opts) {}

  // Adds one frame: the host time of its arrival and the module time of its
  // transmission, the two in nanoseconds.
  void update(std::int64_t host_ns, std::int64_t device_ns) {
    const std::int64_t sample = host_ns - device_ns;
    if (samples_ == 0 || device_ns < last_device_ns_) {
      // The first frame, or the module started again.
      offset_ns_ = sample;
      samples_ = 1;
      steps_ = 0;
    } else {
      const auto rise = static_cast<std::int64_t>(
          opts_.max_drift * static_cast<double>(device_ns - last_device_ns_));
      steps_ = sample - offset_ns_ > opts_.step_threshold_ns ? steps_ + 1 : 0;
      if (steps_ >= opts_.step_samples) {
        offset_ns_ = sample;
        samples_ = 1;
        steps_ = 0;
      } else {
        offset_ns_ = std::min(offset_ns_ + rise, sample);
        ++samples_;
      }
    }
    last_device_ns_ = device_ns;
  }

  void reset() { samples_ = 0; }

  [[nodiscard]] bool converged() const { return samples_ >= opts_.min_samples; }

  // Converts a time of the module clock to the host clock [ns].
  [[nodiscard]] std::int64_t toHost(std::int64_t device_ns) const {
    return device_ns + offset_ns_;
  }

  [[nodiscard]] std::int64_t offset_ns() const { return offset_ns_; }

 private:
  Options opts_;
  std::int64_t offset_ns_ = 0;
  std::int64_t last_device_ns_ = 0;
  int samples_ = 0;
  int steps_ = 0;
};

}  // namespace dwm3000

#endif  // DWM3000_ROS_CLOCK_OFFSET_ESTIMATOR_HPP_
