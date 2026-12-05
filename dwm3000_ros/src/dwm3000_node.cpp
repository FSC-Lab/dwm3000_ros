#include "dwm3000_ros/dwm3000_node.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>

namespace dwm3000 {

namespace {

constexpr std::int64_t kNsPerUs = 1000;
// A measurement time from the module clock must not be later than the
// arrival of its report, or earlier than the arrival by more than this [ns].
constexpr std::int64_t kMaxReportAgeNs = 500'000'000;
// A module sends its status one time each second. A module without a status
// for this time does not operate.
constexpr auto kStatusTimeout = std::chrono::seconds(3);
// The diagnostics give a warning if no range came for this time [s].
constexpr double kRangeStaleAfter = 1.0;
// Constant of the DW3000 receive-level equation for a 64 MHz PRF [dB].
constexpr double kPowerConstant = 121.7;

// The log gives a warning if a peer module gave no range for this time.
constexpr auto kRangeLostAfter = std::chrono::seconds(1);
// Causes of a request without a range that are not a status of the module.
const char* const kTimeout = "timeout";
const char* const kRejected = "rejected";

const char* const kStatusNames[] = {"ok",        "no_response", "rx_error",
                                    "bad_frame", "tx_late",     "no_report"};

float ToDbm(double ratio) {
  return ratio > 0.0
             ? static_cast<float>(10.0 * std::log10(ratio) - kPowerConstant)
             : std::numeric_limits<float>::quiet_NaN();
}

const char* RadioFaultText(std::uint8_t fault) {
  switch (fault) {
    case 1:
      return "the radio chip did not answer after its reset";
    case 2:
      return "the configuration of the radio chip failed";
    case 3:
      return "an access to the radio chip failed after its set-up";
    default:
      return "no cause given";
  }
}

std::string Hex(std::uint16_t address) {
  char text[8];
  std::snprintf(text, sizeof text, "0x%02X", address);
  return text;
}

}  // namespace

Dwm3000Node::Dwm3000Node(const rclcpp::NodeOptions& options)
    : rclcpp::Node("dwm3000", options), updater_(this) {
  using IntList = std::vector<std::int64_t>;

  vehicle_id_ = static_cast<int>(declare_parameter("vehicle_id", 0));
  const auto port_names =
      declare_parameter("ports", std::vector<std::string>{"/dev/ttyUSB0"});
  baud_ = static_cast<int>(declare_parameter("baud", 115200));
  const auto peer_ids = declare_parameter("peer_ids", IntList{});
  const double rate = declare_parameter("rate", 20.0);
  double_sided_ = declare_parameter("double_sided", true);
  range_variance_ = declare_parameter("range_variance", 0.0);
  publish_as_peer_ = declare_parameter("publish_as_peer", false);
  min_range_ = declare_parameter("min_range", -2.0);
  max_range_ = declare_parameter("max_range", 200.0);
  request_timeout_ =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(
              declare_parameter("request_timeout", 0.09)));
  const double report_period = declare_parameter("report_period", 5.0);

  const auto addresses = declare_parameter("modules.addresses", IntList{});
  const auto vehicles = declare_parameter("modules.vehicle_ids", IntList{});
  const auto tags = declare_parameter("modules.tag_indices", IntList{});
  auto offsets =
      declare_parameter("modules.range_offsets", std::vector<double>{});
  if (offsets.empty()) {
    offsets.assign(addresses.size(), 0.0);
  }
  if (vehicles.size() != addresses.size() || tags.size() != addresses.size() ||
      offsets.size() != addresses.size()) {
    throw std::invalid_argument(
        "the modules.* parameters must have the same length");
  }
  if (rate <= 0.0) {
    throw std::invalid_argument("rate must be more than 0");
  }
  for (std::size_t i = 0; i < addresses.size(); ++i) {
    const auto address = static_cast<std::uint16_t>(addresses[i]);
    if (addresses[i] < 0 || addresses[i] > 0xFFFE || vehicles[i] < 0 ||
        vehicles[i] > 255 || tags[i] < 0 || tags[i] > 255 ||
        !modules_
             .emplace(address, Module{static_cast<int>(vehicles[i]),
                                      static_cast<int>(tags[i]), offsets[i]})
             .second) {
      throw std::invalid_argument("modules entry " + std::to_string(i) +
                                  " is out of range or has a duplicate "
                                  "address");
    }
    for (const std::int64_t peer : peer_ids) {
      if (peer == vehicles[i]) {
        targets_.push_back(address);
      }
    }
  }

  range_pub_ = create_publisher<colosys_msgs::msg::Range>(
      "uwb/range", rclcpp::QoS(100).reliable());
  detail_pub_ = create_publisher<dwm3000_msgs::msg::RangeDetail>(
      "uwb/range_detail", rclcpp::QoS(100).reliable());

  updater_.setHardwareID("dwm3000 vehicle " + std::to_string(vehicle_id_));
  ports_.resize(port_names.size());
  for (std::size_t i = 0; i < ports_.size(); ++i) {
    updater_.add("UWB module on " + port_names[i],
                 [this, i](diagnostic_updater::DiagnosticStatusWrapper& stat) {
                   diagnose(i, stat);
                 });
    Device::Callbacks cbs;
    cbs.now_ns = [this] { return get_clock()->now().nanoseconds(); };
    cbs.on_frame = [this, i](const Frame& frame, std::int64_t rx_ns) {
      onFrame(i, frame, rx_ns);
    };
    cbs.on_link = [this, i](bool up, const std::string& what) {
      onLink(i, up, what);
    };
    // The callbacks wait for the lock, thus they see the device in place.
    const std::lock_guard lock(mutex_);
    ports_[i].name = port_names[i];
    ports_[i].device = std::make_unique<Device>(
        Device::Options{port_names[i], baud_, 1.0}, std::move(cbs));
  }

  if (targets_.empty()) {
    RCLCPP_INFO(get_logger(),
                "no module of a peer vehicle: the node only monitors its "
                "modules");
  } else {
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                               [this] { tick(); });
    if (report_period > 0.0) {
      report_timer_ = create_wall_timer(
          std::chrono::duration<double>(report_period), [this] { report(); });
    }
  }
}

Dwm3000Node::~Dwm3000Node() {
  timer_.reset();
  report_timer_.reset();
  // The device threads use this object, and their callbacks use the
  // devices; stop all threads before a member goes.
  for (Port& port : ports_) {
    port.device->stop();
  }
}

void Dwm3000Node::onLink(std::size_t index, bool up, const std::string& what) {
  const std::lock_guard lock(mutex_);
  Port& port = ports_[index];
  port.link_error = what;
  port.address.reset();
  port.local = false;
  port.radio_ok = false;
  port.compatible = false;
  port.report_expected = false;
  port.last_status.reset();
  port.clock.reset();
  if (pending_ == index) {
    pending_.reset();
  }
  const std::string& name = port.name;
  if (up) {
    RCLCPP_INFO(get_logger(), "%s is open", name.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "%s is down: %s", name.c_str(), what.c_str());
  }
}

void Dwm3000Node::onFrame(std::size_t index, const Frame& frame,
                          std::int64_t rx_ns) {
  const std::lock_guard lock(mutex_);
  Port& port = ports_[index];
  // The send time of the module is before the first byte of the frame, thus
  // the time of the frame on the wire is not transport delay.
  const auto wire_ns =
      static_cast<std::int64_t>(frame.wire_size) * 10'000'000'000LL / baud_;

  if (frame.type == static_cast<std::uint8_t>(FrameType::kStatus)) {
    const auto status = DecodeStatus(frame.payload);
    if (!status) {
      ++port.counters.undecodable;
      return;
    }
    port.clock.update(
        rx_ns - wire_ns,
        static_cast<std::int64_t>(status->send_time_us) * kNsPerUs);
    onStatus(index, *status);
  } else if (frame.type == static_cast<std::uint8_t>(FrameType::kRangeReport)) {
    const auto report = DecodeRangeReport(frame.payload);
    if (!report) {
      ++port.counters.undecodable;
      return;
    }
    port.clock.update(
        rx_ns - wire_ns,
        static_cast<std::int64_t>(report->send_time_us) * kNsPerUs);
    if (pending_ == index &&
        report->request_id == port.last_request.request_id) {
      pending_.reset();
    }
    onReport(index, *report, rx_ns, rx_ns - wire_ns);
  } else {
    ++port.counters.undecodable;
  }
}

Dwm3000Node::PortState Dwm3000Node::stateOf(std::size_t index,
                                            SteadyTime now) const {
  const Port& port = ports_[index];
  if (!port.device->connected()) {
    return PortState::kDown;
  }
  if (!port.address || !port.last_status) {
    return PortState::kNoStatus;
  }
  if (now - *port.last_status > kStatusTimeout) {
    return PortState::kSilent;
  }
  if (!port.compatible) {
    return PortState::kIncompatible;
  }
  if (!port.radio_ok) {
    return PortState::kRadioFailure;
  }
  if (!port.local) {
    return PortState::kNotLocal;
  }
  // Two modules with one address would be published as one tag.
  for (std::size_t i = 0; i < ports_.size(); ++i) {
    if (i != index && ports_[i].address == port.address) {
      return PortState::kDuplicate;
    }
  }
  return PortState::kReady;
}

void Dwm3000Node::onStatus(std::size_t index, const Status& status) {
  Port& port = ports_[index];
  const std::uint16_t address = status.address;
  port.status = status;
  port.last_status = std::chrono::steady_clock::now();
  port.radio_ok = status.radio_ok;
  port.radio_fault = status.radio_fault;
  port.compatible = status.protocol_version == kProtocolVersion;
  if (port.address == address) {
    return;
  }
  port.address = address;
  const auto module = modules_.find(address);
  port.local =
      module != modules_.end() && module->second.vehicle == vehicle_id_;
  const std::string& name = port.name;
  if (port.local) {
    RCLCPP_INFO(get_logger(), "%s: module %s is tag %d of this vehicle",
                name.c_str(), Hex(address).c_str(), module->second.tag);
  } else {
    RCLCPP_ERROR(get_logger(),
                 "%s: module %s is not a module of vehicle %d in "
                 "modules.addresses; the node does not use it",
                 name.c_str(), Hex(address).c_str(), vehicle_id_);
  }
  if (!status.radio_ok) {
    RCLCPP_ERROR(get_logger(), "%s: module %s reports a radio failure: %s",
                 name.c_str(), Hex(address).c_str(),
                 RadioFaultText(status.radio_fault));
  }
  if (!port.compatible) {
    RCLCPP_ERROR(get_logger(),
                 "%s: module %s uses protocol version %d, this driver uses "
                 "%d; the node does not use the module",
                 name.c_str(), Hex(address).c_str(), status.protocol_version,
                 kProtocolVersion);
  }
}

void Dwm3000Node::onReport(std::size_t index, const RangeReport& report,
                           std::int64_t rx_ns, std::int64_t arrival_ns) {
  Port& port = ports_[index];
  Counters& counters = port.counters;
  // One report for each request: a second report with the same identifier is
  // not a new measurement.
  if (!port.report_expected ||
      report.request_id != port.last_request.request_id) {
    ++counters.rejected;
    return;
  }
  port.report_expected = false;
  if (stateOf(index, std::chrono::steady_clock::now()) != PortState::kReady) {
    ++counters.rejected;
    return;
  }

  if (report.status != RangeStatus::kOk) {
    const auto status = static_cast<std::size_t>(report.status);
    if (status < counters.failures.size()) {
      ++counters.failures[status];
      linkOf(port).addFailure(kStatusNames[status]);
    } else {
      ++counters.rejected;
      linkOf(port).addFailure(kRejected);
    }
    return;
  }

  const auto remote = modules_.find(report.responder_address);
  if (report.initiator_address != *port.address ||
      report.responder_address != port.last_request.responder_address ||
      report.double_sided != port.last_request.double_sided ||
      remote == modules_.end() || !std::isfinite(report.range) ||
      report.range < min_range_ || report.range > max_range_) {
    ++counters.rejected;
    linkOf(port).addFailure(kRejected);
    return;
  }
  const Module& self = modules_.at(*port.address);
  const Module& peer = remote->second;

  std::int64_t stamp_ns = arrival_ns;
  bool device_time = false;
  if (port.clock.converged()) {
    const std::int64_t t = port.clock.toHost(
        static_cast<std::int64_t>(report.measure_time_us) * kNsPerUs);
    device_time = t <= rx_ns && t >= rx_ns - kMaxReportAgeNs;
    if (device_time) {
      stamp_ns = t;
    }
  }
  if (!device_time) {
    ++counters.host_stamps;
  }
  const rcl_clock_type_t clock_type = get_clock()->get_clock_type();

  colosys_msgs::msg::Range range;
  range.stamp = rclcpp::Time(stamp_ns, clock_type);
  range.initiator = static_cast<std::uint8_t>(self.vehicle);
  range.peer = static_cast<std::uint8_t>(peer.vehicle);
  range.tag_i = static_cast<std::uint8_t>(self.tag);
  range.tag_j = static_cast<std::uint8_t>(peer.tag);
  range.range = report.range - self.range_offset - peer.range_offset;
  range.variance = range_variance_;
  if (publish_as_peer_) {
    // The range is the same in the two directions. The consumer accepts
    // only ranges that its leader started, thus a node on the other vehicle
    // gives the range as the measurement of the peer.
    std::swap(range.initiator, range.peer);
    std::swap(range.tag_i, range.tag_j);
  }
  range_pub_->publish(range);

  dwm3000_msgs::msg::RangeDetail detail;
  detail.header.stamp = range.stamp;
  detail.receive_stamp = rclcpp::Time(rx_ns, clock_type);
  detail.device_time = device_time;
  detail.request_id = report.request_id;
  detail.initiator_address = *port.address;
  detail.responder_address = remote->first;
  detail.initiator = static_cast<std::uint8_t>(self.vehicle);
  detail.peer = static_cast<std::uint8_t>(peer.vehicle);
  detail.tag_i = static_cast<std::uint8_t>(self.tag);
  detail.tag_j = static_cast<std::uint8_t>(peer.tag);
  detail.double_sided = report.double_sided;
  detail.raw_range = report.range;
  detail.range = range.range;
  detail.round1 = report.round1;
  detail.reply1 = report.reply1;
  detail.round2 = report.round2;
  detail.reply2 = report.reply2;
  detail.clock_offset_ppm =
      static_cast<double>(report.clock_offset) / (1 << 26) * 1e6;
  const double n2 = static_cast<double>(report.accum_count) *
                    static_cast<double>(report.accum_count);
  if (n2 > 0.0) {
    // The first-path amplitudes have two fractional bits.
    const double f1 = report.first_path_amp1 / 4.0;
    const double f2 = report.first_path_amp2 / 4.0;
    const double f3 = report.first_path_amp3 / 4.0;
    const double gain = 6.0 * report.dgc_decision;
    detail.rx_power = ToDbm(report.cir_power * 2097152.0 / n2) + gain;
    detail.first_path_power = ToDbm((f1 * f1 + f2 * f2 + f3 * f3) / n2) + gain;
  } else {
    detail.rx_power = std::numeric_limits<float>::quiet_NaN();
    detail.first_path_power = std::numeric_limits<float>::quiet_NaN();
  }
  detail_pub_->publish(detail);

  ++counters.ranges;
  port.last_range = std::chrono::steady_clock::now();
  if (const auto message = linkOf(port).addRange(*port.last_range, range.range,
                                                 detail.first_path_power)) {
    RCLCPP_INFO(get_logger(), "%s: %s", linkName(port, remote->first).c_str(),
                message->c_str());
  }
}

LinkMonitor& Dwm3000Node::linkOf(Port& port) {
  return port.links[port.last_request.responder_address];
}

std::string Dwm3000Node::linkName(const Port& port, std::uint16_t peer) const {
  return (port.address ? Hex(*port.address) : port.name) + " -> " + Hex(peer);
}

void Dwm3000Node::report() {
  const std::lock_guard lock(mutex_);
  const auto now = std::chrono::steady_clock::now();
  for (Port& port : ports_) {
    for (auto& [peer, link] : port.links) {
      if (const auto text = link.summary(now)) {
        RCLCPP_INFO(get_logger(), "%s: %s", linkName(port, peer).c_str(),
                    text->c_str());
      }
    }
  }
}

void Dwm3000Node::tick() {
  const std::lock_guard lock(mutex_);
  const auto now = std::chrono::steady_clock::now();
  for (Port& port : ports_) {
    for (auto& [peer, link] : port.links) {
      if (const auto message = link.checkLost(now, kRangeLostAfter)) {
        RCLCPP_WARN(get_logger(), "%s: %s", linkName(port, peer).c_str(),
                    message->c_str());
      }
    }
  }
  if (pending_) {
    // A new request would make the module abandon the exchange in progress.
    if (now - pending_since_ < request_timeout_) {
      return;
    }
    ++ports_[*pending_].counters.timeouts;
    linkOf(ports_[*pending_]).addFailure(kTimeout);
    pending_.reset();
  }
  if (ports_.empty()) {
    return;
  }
  // The slots go through the ports first, thus two exchanges in sequence
  // use different modules when more than one module is ready.
  const std::size_t slots = ports_.size() * targets_.size();
  for (std::size_t k = 0; k < slots; ++k) {
    const std::size_t slot = cursor_;
    cursor_ = (cursor_ + 1) % slots;
    const std::size_t index = slot % ports_.size();
    Port& port = ports_[index];
    if (stateOf(index, now) != PortState::kReady) {
      continue;
    }
    RangeRequest request;
    request.request_id = next_request_id_++;
    request.responder_address = targets_[slot / ports_.size()];
    request.double_sided = double_sided_;
    if (!port.device->send(EncodeFrame(request))) {
      continue;
    }
    port.last_request = request;
    linkOf(port).addRequest(now);
    port.report_expected = true;
    ++port.counters.requests;
    pending_ = index;
    pending_since_ = now;
    return;
  }
}

void Dwm3000Node::diagnose(std::size_t index,
                           diagnostic_updater::DiagnosticStatusWrapper& stat) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  const std::lock_guard lock(mutex_);
  const Port& port = ports_[index];
  const Counters& counters = port.counters;

  double range_age = std::numeric_limits<double>::infinity();
  if (port.last_range) {
    range_age = std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                              *port.last_range)
                    .count();
  }

  switch (stateOf(index, std::chrono::steady_clock::now())) {
    case PortState::kDown:
      stat.summary(DiagnosticStatus::ERROR,
                   "the serial port is down: " + port.link_error);
      break;
    case PortState::kNoStatus:
      stat.summary(DiagnosticStatus::WARN, "no status frame from the module");
      break;
    case PortState::kSilent:
      stat.summary(DiagnosticStatus::ERROR, "the module does not answer");
      break;
    case PortState::kIncompatible:
      stat.summary(DiagnosticStatus::ERROR,
                   "the module uses a different protocol version");
      break;
    case PortState::kRadioFailure:
      stat.summary(DiagnosticStatus::ERROR,
                   std::string("the module reports a radio failure: ") +
                       RadioFaultText(port.radio_fault));
      break;
    case PortState::kNotLocal:
      stat.summary(DiagnosticStatus::ERROR,
                   "the module is not a module of this vehicle");
      break;
    case PortState::kDuplicate:
      stat.summary(DiagnosticStatus::ERROR,
                   "a second module has the same address");
      break;
    case PortState::kReady:
      if (!targets_.empty() && range_age > kRangeStaleAfter) {
        stat.summary(DiagnosticStatus::WARN, "no range in the last second");
      } else {
        stat.summary(DiagnosticStatus::OK, "ok");
      }
      break;
  }

  stat.add("port", port.name);
  stat.add("address", port.address ? Hex(*port.address) : "unknown");
  stat.add("connections", port.device->connections());
  stat.add("bad frames", port.device->bad_frames());
  stat.add("undecodable frames", counters.undecodable);
  stat.add("requests", counters.requests);
  stat.add("ranges", counters.ranges);
  stat.add("request timeouts", counters.timeouts);
  stat.add("rejected reports", counters.rejected);
  for (std::size_t i = 1; i < counters.failures.size(); ++i) {
    stat.add(std::string("failed: ") + kStatusNames[i], counters.failures[i]);
  }
  stat.add("ranges with host time", counters.host_stamps);
  stat.add("clock offset converged", port.clock.converged());
  stat.add("seconds since last range", range_age);
  if (port.last_status) {
    // The counters of the module itself, from its last status frame.
    stat.add("module: firmware version", port.status.firmware_version);
    stat.add("module: polls answered", port.status.polls_answered);
    stat.add("module: ranges ok", port.status.ranges_ok);
    stat.add("module: ranges failed", port.status.ranges_failed);
    stat.add("module: bad serial frames", port.status.bad_serial_frames);
  }
}

}  // namespace dwm3000
