#ifndef DWM3000_ROS_DWM3000_NODE_HPP_
#define DWM3000_ROS_DWM3000_NODE_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "colosys_msgs/msg/range.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "dwm3000_msgs/msg/range_detail.hpp"
#include "dwm3000_ros/clock_offset_estimator.hpp"
#include "dwm3000_ros/device.hpp"
#include "dwm3000_ros/link_monitor.hpp"
#include "dwm3000_ros/wire.hpp"
#include "rclcpp/rclcpp.hpp"

namespace dwm3000 {

// The driver of the UWB modules of one vehicle.
//
// The node commands the modules on its serial ports to range to the modules
// of the peer vehicles, one exchange at a time, and publishes each valid
// range on `uwb/range` (colosys_msgs/Range) and `uwb/range_detail`. A range
// that fails a check is counted and not published. The README of the
// package gives the parameters.
class Dwm3000Node : public rclcpp::Node {
 public:
  explicit Dwm3000Node(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~Dwm3000Node() override;

 private:
  using SteadyTime = std::chrono::steady_clock::time_point;

  // One module of the team, from the `modules.*` parameters.
  struct Module {
    int vehicle;
    int tag;
    double range_offset;
  };

  struct Counters {
    std::uint64_t requests = 0;
    std::uint64_t ranges = 0;
    // Reports with a status that is not RANGE_OK, by status.
    std::array<std::uint64_t, kNumRangeStatus> failures{};
    std::uint64_t timeouts = 0;
    std::uint64_t rejected = 0;
    std::uint64_t undecodable = 0;
    std::uint64_t host_stamps = 0;
  };

  struct Port {
    // Path of the serial port. The callbacks of the device use this copy,
    // because they can run while the device goes away.
    std::string name;
    std::unique_ptr<Device> device;
    ClockOffsetEstimator clock;
    // The module on the port; known after its first status frame.
    std::optional<std::uint16_t> address;
    // True if the module is in the table as a module of this vehicle.
    bool local = false;
    bool radio_ok = false;
    std::uint8_t radio_fault = 0;
    // True if the module uses the protocol version of this driver.
    bool compatible = false;
    std::string link_error;
    // The last status frame and its time.
    Status status;
    std::optional<SteadyTime> last_status;
    // The last request to the module, and if its report is still to come.
    RangeRequest last_request;
    bool report_expected = false;
    std::optional<SteadyTime> last_range;
    Counters counters;
    // The log text for the exchanges with each peer module, by its address.
    std::map<std::uint16_t, LinkMonitor> links;
  };

  // Why the node cannot use the module on a port.
  enum class PortState {
    kReady,
    kDown,
    kNoStatus,
    kSilent,
    kIncompatible,
    kRadioFailure,
    kNotLocal,
    kDuplicate,
  };

  [[nodiscard]] PortState stateOf(std::size_t index, SteadyTime now) const;
  void onLink(std::size_t index, bool up, const std::string& what);
  void onFrame(std::size_t index, const Frame& frame, std::int64_t rx_ns);
  void onStatus(std::size_t index, const Status& status);
  // `arrival_ns` is the receive time `rx_ns` minus the time of the frame on
  // the wire.
  void onReport(std::size_t index, const RangeReport& report,
                std::int64_t rx_ns, std::int64_t arrival_ns);
  void tick();
  // The monitor of the exchanges of a port with the module of its last
  // request.
  [[nodiscard]] LinkMonitor& linkOf(Port& port);
  // Start of a log message about the exchanges of a port with a peer module.
  [[nodiscard]] std::string linkName(const Port& port,
                                     std::uint16_t peer) const;
  // Writes the summary of each link to the log.
  void report();
  void diagnose(std::size_t index,
                diagnostic_updater::DiagnosticStatusWrapper& stat);

  int vehicle_id_ = 0;
  int baud_ = 115200;
  bool double_sided_ = true;
  double range_variance_ = 0.0;
  bool publish_as_peer_ = false;
  double min_range_ = -2.0;
  double max_range_ = 200.0;
  std::chrono::steady_clock::duration request_timeout_{};
  std::map<std::uint16_t, Module> modules_;
  // Addresses of the modules of the peer vehicles, in the order of the table.
  std::vector<std::uint16_t> targets_;

  std::mutex mutex_;  // Guards the members below.
  std::vector<Port> ports_;
  std::size_t cursor_ = 0;
  std::uint32_t next_request_id_ = 1;
  // Index of the port with the exchange in progress.
  std::optional<std::size_t> pending_;
  // Start time of the exchange in progress.
  SteadyTime pending_since_;

  rclcpp::Publisher<colosys_msgs::msg::Range>::SharedPtr range_pub_;
  rclcpp::Publisher<dwm3000_msgs::msg::RangeDetail>::SharedPtr detail_pub_;
  diagnostic_updater::Updater updater_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr report_timer_;
};

}  // namespace dwm3000

#endif  // DWM3000_ROS_DWM3000_NODE_HPP_
