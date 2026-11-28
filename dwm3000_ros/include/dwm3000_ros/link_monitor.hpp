#ifndef DWM3000_ROS_LINK_MONITOR_HPP_
#define DWM3000_ROS_LINK_MONITOR_HPP_

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <optional>
#include <string>

namespace dwm3000 {

// The text that the node writes to its log about the exchanges of one module
// with one peer module.
//
// The monitor gives a message when the first range comes, when no range came
// for some time, and when the ranges come again. It also gives a summary of
// the exchanges since the last summary.
class LinkMonitor {
 public:
  using Time = std::chrono::steady_clock::time_point;
  using Duration = std::chrono::steady_clock::duration;

  void addRequest(Time now) {
    if (!start_) {
      start_ = now;
    }
    ++requests_;
  }

  // Adds a request that gave no range. `cause` must be a string literal.
  void addFailure(const char* cause) {
    ++failures_[cause];
    last_failure_ = cause;
  }

  // Adds a range [m] and the power of its first path [dBm] (NaN if not
  // known). Returns a message if the range is the first range or the first
  // range after a loss.
  std::optional<std::string> addRange(Time now, double range,
                                      double first_path_power) {
    ++ranges_;
    sum_ += range;
    sum_squares_ += range * range;
    if (std::isfinite(first_path_power)) {
      ++powers_;
      power_sum_ += first_path_power;
    }

    std::optional<std::string> message;
    if (state_ == State::kNoRange) {
      message = Format("first range, %.3f m", range);
    } else if (state_ == State::kLost) {
      message = Format("ranges again after %.1f s", Seconds(now - last_range_));
    }
    state_ = State::kRanges;
    last_range_ = now;
    last_failure_ = nullptr;
    return message;
  }

  // Returns a message if the last range is older than `limit`. Each loss
  // gives one message.
  std::optional<std::string> checkLost(Time now, Duration limit) {
    if (state_ != State::kRanges || now - last_range_ <= limit) {
      return std::nullopt;
    }
    state_ = State::kLost;
    std::string message = Format("no range for %.1f s", Seconds(limit));
    if (last_failure_ != nullptr) {
      message += std::string(" (last failure: ") + last_failure_ + ")";
    }
    return message;
  }

  // Returns the summary of the exchanges since the last summary, and starts
  // a new summary. Returns nothing if the node sent no request in this time.
  std::optional<std::string> summary(Time now) {
    const double seconds = start_ ? Seconds(now - *start_) : 0.0;
    start_ = now;
    if (requests_ == 0 && ranges_ == 0) {
      return std::nullopt;
    }
    const auto ranges = static_cast<double>(ranges_);
    std::string text =
        Format("%.1f Hz, ", seconds > 0.0 ? ranges / seconds : 0.0) +
        std::to_string(ranges_) + " of " + std::to_string(requests_) + " ok";
    const char* separator = " (";
    for (const auto& [cause, count] : failures_) {
      text += separator + std::to_string(count) + " " + cause;
      separator = ", ";
    }
    if (!failures_.empty()) {
      text += ")";
    }
    if (ranges_ > 0) {
      const double mean = sum_ / ranges;
      const double variance = sum_squares_ / ranges - mean * mean;
      text += Format(", range %.3f m", mean);
      text += Format(", std %.3f m", std::sqrt(std::fmax(variance, 0.0)));
    }
    if (powers_ > 0) {
      text += Format(", first path %.0f dBm",
                     power_sum_ / static_cast<double>(powers_));
    }
    requests_ = 0;
    ranges_ = 0;
    powers_ = 0;
    sum_ = 0.0;
    sum_squares_ = 0.0;
    power_sum_ = 0.0;
    failures_.clear();
    return text;
  }

 private:
  enum class State { kNoRange, kRanges, kLost };

  static double Seconds(Duration duration) {
    return std::chrono::duration<double>(duration).count();
  }

  static std::string Format(const char* format, double value) {
    char text[64];
    std::snprintf(text, sizeof text, format, value);
    return text;
  }

  State state_ = State::kNoRange;
  Time last_range_;
  const char* last_failure_ = nullptr;
  // The values below are for the time since the last summary.
  std::optional<Time> start_;
  std::uint64_t requests_ = 0;
  std::uint64_t ranges_ = 0;
  std::uint64_t powers_ = 0;
  double sum_ = 0.0;
  double sum_squares_ = 0.0;
  double power_sum_ = 0.0;
  // The map compares the text of the causes.
  std::map<std::string, std::uint64_t> failures_;
};

}  // namespace dwm3000

#endif  // DWM3000_ROS_LINK_MONITOR_HPP_
