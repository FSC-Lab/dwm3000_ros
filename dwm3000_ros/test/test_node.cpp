#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <thread>
#include <utility>
#include <vector>

#include "colosys_msgs/msg/range.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "dwm3000_msgs/msg/range_detail.hpp"
#include "dwm3000_ros/dwm3000_node.hpp"
#include "dwm3000_ros/fake_device.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {

using namespace std::chrono_literals;
using colosys_msgs::msg::Range;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using dwm3000::FakeDevice;
using dwm3000_msgs::msg::RangeDetail;

// Distance between the module `initiator` and the module `responder`.
double TrueRange(std::uint16_t initiator, std::uint16_t responder) {
  return 1.0 + 0.1 * (initiator - 0x10) + 0.01 * (responder - 0x20);
}

FakeDevice::Options FakeOptions(std::uint16_t address) {
  FakeDevice::Options opts;
  opts.address = address;
  opts.status_period = 0.02;
  opts.range = [address](std::uint16_t responder) {
    return TrueRange(address, responder);
  };
  return opts;
}

class NodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // Starts the driver of vehicle 0 with the modules 0x10 and 0x11 on `ports`
  // and the modules 0x20 and 0x21 on vehicle 1.
  void start(const std::vector<std::string>& ports,
             std::vector<rclcpp::Parameter> extra = {}) {
    std::vector<rclcpp::Parameter> params = {
        {"vehicle_id", 0},
        {"ports", ports},
        {"peer_ids", std::vector<std::int64_t>{1}},
        {"rate", 200.0},
        {"request_timeout", 0.02},
        {"modules.addresses",
         std::vector<std::int64_t>{0x10, 0x11, 0x20, 0x21}},
        {"modules.vehicle_ids", std::vector<std::int64_t>{0, 0, 1, 1}},
        {"modules.tag_indices", std::vector<std::int64_t>{0, 1, 0, 1}},
        {"modules.range_offsets", std::vector<double>{0.5, 0.25, 0.125, 0.0}},
        {"diagnostic_updater.period", 0.1}};
    params.insert(params.end(), extra.begin(), extra.end());
    node_ = std::make_shared<dwm3000::Dwm3000Node>(
        rclcpp::NodeOptions().parameter_overrides(params));

    listener_ = std::make_shared<rclcpp::Node>("listener");
    range_sub_ = listener_->create_subscription<Range>(
        "uwb/range", rclcpp::QoS(100).reliable(), [this](const Range& msg) {
          receive_ns_.push_back(listener_->now().nanoseconds());
          ranges_.push_back(msg);
        });
    detail_sub_ = listener_->create_subscription<RangeDetail>(
        "uwb/range_detail", rclcpp::QoS(100).reliable(),
        [this](const RangeDetail& msg) { details_.push_back(msg); });
    diag_sub_ = listener_->create_subscription<DiagnosticArray>(
        "/diagnostics", 10, [this](const DiagnosticArray& msg) {
          for (const auto& status : msg.status) {
            levels_[status.name] = status.level;
          }
        });
    executor_.add_node(node_);
    executor_.add_node(listener_);
  }

  void spinFor(std::chrono::milliseconds time) {
    const auto end = std::chrono::steady_clock::now() + time;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(10ms);
      std::this_thread::sleep_for(1ms);
    }
  }

  // Keeps the ranges and the details that came as pairs.
  void trimToPairs() {
    const std::size_t n = std::min(ranges_.size(), details_.size());
    ASSERT_LE(ranges_.size() - n, 1u);
    ASSERT_LE(details_.size() - n, 1u);
    ranges_.resize(n);
    details_.resize(n);
    receive_ns_.resize(n);
  }

  void TearDown() override {
    executor_.remove_node(node_);
    executor_.remove_node(listener_);
    node_.reset();
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<dwm3000::Dwm3000Node> node_;
  rclcpp::Node::SharedPtr listener_;
  rclcpp::Subscription<Range>::SharedPtr range_sub_;
  rclcpp::Subscription<RangeDetail>::SharedPtr detail_sub_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr diag_sub_;
  std::vector<Range> ranges_;
  std::vector<std::int64_t> receive_ns_;
  std::vector<RangeDetail> details_;
  std::map<std::string, std::uint8_t> levels_;
};

TEST_F(NodeTest, PublishesEachTagPairWithIdsOffsetsAndDeviceTime) {
  FakeDevice a(FakeOptions(0x10));
  FakeDevice b(FakeOptions(0x11));
  start({a.path(), b.path()});
  spinFor(1500ms);

  ASSERT_GT(ranges_.size(), 100u);
  // The two topics are separate: the last message of one can be on its way
  // when the spin stops.
  trimToPairs();
  const double offsets[2][2] = {{0.5 + 0.125, 0.5}, {0.25 + 0.125, 0.25}};
  std::map<std::pair<int, int>, int> count;
  int device_time = 0;
  for (std::size_t k = 0; k < ranges_.size(); ++k) {
    const Range& r = ranges_[k];
    const RangeDetail& d = details_[k];
    EXPECT_EQ(r.initiator, 0);
    EXPECT_EQ(r.peer, 1);
    ASSERT_LT(r.tag_i, 2);
    ASSERT_LT(r.tag_j, 2);
    ++count[{r.tag_i, r.tag_j}];
    const double raw = TrueRange(0x10 + r.tag_i, 0x20 + r.tag_j);
    EXPECT_NEAR(r.range, raw - offsets[r.tag_i][r.tag_j], 1e-12);
    EXPECT_EQ(r.variance, 0.0);

    EXPECT_EQ(d.initiator_address, 0x10 + r.tag_i);
    EXPECT_EQ(d.responder_address, 0x20 + r.tag_j);
    EXPECT_NEAR(d.raw_range, raw, 1e-12);
    EXPECT_TRUE(d.double_sided);
    EXPECT_TRUE(std::isfinite(d.rx_power));
    EXPECT_TRUE(std::isfinite(d.first_path_power));
    EXPECT_LT(d.first_path_power, d.rx_power);

    // The measurement time is before the arrival, and not older than the
    // latency of the fake module plus the scheduling of the test.
    const std::int64_t stamp = rclcpp::Time(r.stamp).nanoseconds();
    const std::int64_t age = receive_ns_[k] - stamp;
    EXPECT_GE(age, 0);
    EXPECT_LT(age, 100'000'000);
    if (d.device_time) {
      ++device_time;
      const std::int64_t rx = rclcpp::Time(d.receive_stamp).nanoseconds();
      // The fake module measures 4 ms before it sends the report.
      EXPECT_GE(rx - stamp, 3'000'000);
      EXPECT_LT(rx - stamp, 30'000'000);
    }
  }
  EXPECT_GT(device_time, static_cast<int>(ranges_.size()) / 2);
  ASSERT_EQ(count.size(), 4u);
  for (const auto& [pair, n] : count) {
    EXPECT_GT(n, static_cast<int>(ranges_.size()) / 8);
  }
  EXPECT_EQ(levels_["dwm3000: UWB module on " + a.path()],
            DiagnosticStatus::OK);
  EXPECT_EQ(levels_["dwm3000: UWB module on " + b.path()],
            DiagnosticStatus::OK);
}

TEST_F(NodeTest, NoWrongRangeWithDamagedFailedAndMissingReports) {
  auto opts_a = FakeOptions(0x10);
  opts_a.corrupt_prob = 0.3;
  opts_a.fail_prob = 0.2;
  auto opts_b = FakeOptions(0x11);
  opts_b.silent_prob = 0.3;
  opts_b.latency = 0.001;
  FakeDevice a(opts_a);
  FakeDevice b(opts_b);
  start({a.path(), b.path()});
  spinFor(1500ms);

  ASSERT_GT(ranges_.size(), 30u);
  std::set<int> tags;
  for (const Range& r : ranges_) {
    const double raw = TrueRange(0x10 + r.tag_i, 0x20 + r.tag_j);
    const double offset =
        (r.tag_i == 0 ? 0.5 : 0.25) + (r.tag_j == 0 ? 0.125 : 0.0);
    EXPECT_NEAR(r.range, raw - offset, 1e-12);
    tags.insert(r.tag_i);
  }
  EXPECT_EQ(tags.size(), 2u);
  // Each request gives a maximum of one range.
  EXPECT_LE(ranges_.size(), a.requests() + b.requests());
}

TEST_F(NodeTest, RangeOutOfBoundsIsNotPublished) {
  auto opts = FakeOptions(0x10);
  opts.range = [](std::uint16_t responder) {
    return responder == 0x20 ? 3.0 : 1e6;
  };
  FakeDevice a(opts);
  start({a.path()});
  spinFor(800ms);

  ASSERT_GT(ranges_.size(), 10u);
  for (const Range& r : ranges_) {
    EXPECT_EQ(r.tag_j, 0);
  }
}

TEST_F(NodeTest, NegativeRangeIsNotPublished) {
  auto opts = FakeOptions(0x10);
  opts.range = [](std::uint16_t responder) {
    return responder == 0x20 ? 3.0 : -150.0;
  };
  FakeDevice a(opts);
  start({a.path()});
  spinFor(800ms);

  ASSERT_GT(ranges_.size(), 10u);
  for (const Range& r : ranges_) {
    EXPECT_EQ(r.tag_j, 0);
  }
}

TEST_F(NodeTest, TwoModulesWithOneAddressAreNotUsed) {
  FakeDevice a(FakeOptions(0x10));
  FakeDevice b(FakeOptions(0x10));
  start({a.path(), b.path()});
  spinFor(800ms);

  // The first module can range before the second module gives its address.
  const std::size_t early = ranges_.size();
  spinFor(500ms);
  EXPECT_EQ(ranges_.size(), early);
  EXPECT_EQ(levels_["dwm3000: UWB module on " + a.path()],
            DiagnosticStatus::ERROR);
  EXPECT_EQ(levels_["dwm3000: UWB module on " + b.path()],
            DiagnosticStatus::ERROR);
}

TEST_F(NodeTest, ReportsLaterThanOnePeriodDoNotStopTheRanging) {
  auto opts = FakeOptions(0x10);
  opts.latency = 0.012;
  FakeDevice a(opts);
  start({a.path()}, {{"request_timeout", 0.05}});
  spinFor(1200ms);

  // The period is 5 ms and a report needs 12 ms.
  EXPECT_GT(ranges_.size(), 40u);
  EXPECT_LE(ranges_.size(), a.requests());
  // The node waits for each report: it sends no request that the module
  // would have to abandon.
  EXPECT_LE(a.requests(), ranges_.size() + 2);
}

TEST_F(NodeTest, ModuleThatStopsIsReported) {
  FakeDevice a(FakeOptions(0x10));
  start({a.path()});
  spinFor(500ms);
  ASSERT_FALSE(ranges_.empty());
  EXPECT_EQ(levels_["dwm3000: UWB module on " + a.path()],
            DiagnosticStatus::OK);

  a.pause(true);
  spinFor(3500ms);
  const std::uint64_t requests = a.requests();
  levels_.clear();
  spinFor(400ms);
  EXPECT_EQ(levels_["dwm3000: UWB module on " + a.path()],
            DiagnosticStatus::ERROR);
  EXPECT_EQ(a.requests(), requests);

  a.pause(false);
  ranges_.clear();
  levels_.clear();
  spinFor(1500ms);
  EXPECT_GT(ranges_.size(), 20u);
  EXPECT_EQ(levels_["dwm3000: UWB module on " + a.path()],
            DiagnosticStatus::OK);
}

TEST_F(NodeTest, RangeIsPublishedAsTheMeasurementOfThePeer) {
  FakeDevice a(FakeOptions(0x11));
  start({a.path()}, {{"publish_as_peer", true}});
  spinFor(800ms);

  ASSERT_GT(ranges_.size(), 10u);
  // The two topics are separate: the last message of one can be on its way
  // when the spin stops.
  trimToPairs();
  for (std::size_t k = 0; k < ranges_.size(); ++k) {
    const Range& r = ranges_[k];
    const RangeDetail& d = details_[k];
    // Module 0x11 is tag 1 of vehicle 0; its peers are the tags of vehicle 1.
    EXPECT_EQ(r.initiator, 1);
    EXPECT_EQ(r.peer, 0);
    EXPECT_EQ(r.tag_j, 1);
    EXPECT_EQ(r.tag_i, d.responder_address - 0x20);
    // The details keep the modules as they did the exchange.
    EXPECT_EQ(d.initiator, 0);
    EXPECT_EQ(d.peer, 1);
    EXPECT_EQ(d.tag_i, 1);
    EXPECT_EQ(d.initiator_address, 0x11);
    EXPECT_EQ(r.range, d.range);
  }
}

TEST_F(NodeTest, TwoModulesPublishAllTagPairsAsThePeer) {
  FakeDevice a(FakeOptions(0x10));
  FakeDevice b(FakeOptions(0x11));
  start({a.path(), b.path()}, {{"publish_as_peer", true}});
  spinFor(1500ms);

  ASSERT_GT(ranges_.size(), 100u);
  std::map<std::pair<int, int>, int> count;
  for (const Range& r : ranges_) {
    EXPECT_EQ(r.initiator, 1);
    EXPECT_EQ(r.peer, 0);
    ASSERT_LT(r.tag_i, 2);
    ASSERT_LT(r.tag_j, 2);
    // tag_i is the tag of the peer vehicle, tag_j the tag of this vehicle.
    ++count[{r.tag_i, r.tag_j}];
    const double raw = TrueRange(0x10 + r.tag_j, 0x20 + r.tag_i);
    const double offset =
        (r.tag_j == 0 ? 0.5 : 0.25) + (r.tag_i == 0 ? 0.125 : 0.0);
    EXPECT_NEAR(r.range, raw - offset, 1e-12);
  }
  ASSERT_EQ(count.size(), 4u);
  for (const auto& [pair, n] : count) {
    EXPECT_GT(n, static_cast<int>(ranges_.size()) / 5);
  }
}

TEST_F(NodeTest, ModuleOfADifferentVehicleIsNotUsed) {
  FakeDevice a(FakeOptions(0x20));
  FakeDevice b(FakeOptions(0x77));
  start({a.path(), b.path()});
  spinFor(800ms);

  EXPECT_TRUE(ranges_.empty());
  EXPECT_EQ(a.requests() + b.requests(), 0u);
  EXPECT_EQ(levels_["dwm3000: UWB module on " + a.path()],
            DiagnosticStatus::ERROR);
}

TEST_F(NodeTest, ContinuesWithOneModuleAndRecoversWhenTheOtherReturns) {
  const std::string link =
      "/tmp/dwm3000_test_node_" + std::to_string(::getpid());
  auto opts_b = FakeOptions(0x11);
  opts_b.link = link;
  FakeDevice a(FakeOptions(0x10));
  auto b = std::make_unique<FakeDevice>(opts_b);
  start({a.path(), link});
  spinFor(600ms);
  ASSERT_FALSE(ranges_.empty());

  b.reset();
  spinFor(300ms);
  ranges_.clear();
  levels_.clear();
  spinFor(500ms);
  ASSERT_GT(ranges_.size(), 20u);
  for (const Range& r : ranges_) {
    EXPECT_EQ(r.tag_i, 0);
  }
  EXPECT_EQ(levels_["dwm3000: UWB module on " + link], DiagnosticStatus::ERROR);
  EXPECT_EQ(levels_["dwm3000: UWB module on " + a.path()],
            DiagnosticStatus::OK);

  b = std::make_unique<FakeDevice>(opts_b);
  spinFor(1500ms);
  ranges_.clear();
  spinFor(500ms);
  std::set<int> tags;
  for (const Range& r : ranges_) {
    tags.insert(r.tag_i);
  }
  EXPECT_EQ(tags.size(), 2u);
}

TEST(NodeShutdown, NodeStopsWhileReportsArrive) {
  rclcpp::init(0, nullptr);
  auto opts = FakeOptions(0x10);
  opts.latency = 0.0;
  FakeDevice a(opts);
  for (int i = 0; i < 40; ++i) {
    auto node = std::make_shared<dwm3000::Dwm3000Node>(
        rclcpp::NodeOptions().parameter_overrides(
            {{"vehicle_id", 0},
             {"ports", std::vector<std::string>{a.path()}},
             {"peer_ids", std::vector<std::int64_t>{1}},
             {"rate", 1000.0},
             {"request_timeout", 0.002},
             {"modules.addresses", std::vector<std::int64_t>{0x10, 0x20}},
             {"modules.vehicle_ids", std::vector<std::int64_t>{0, 1}},
             {"modules.tag_indices", std::vector<std::int64_t>{0, 0}}}));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto end = std::chrono::steady_clock::now() + 60ms + 3ms * (i % 7);
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some(2ms);
    }
    executor.remove_node(node);
    node.reset();
  }
  EXPECT_GT(a.requests(), 100u);
  rclcpp::shutdown();
}

TEST(NodeParameters, TableWithDifferentLengthsIsRefused) {
  rclcpp::init(0, nullptr);
  EXPECT_THROW(
      dwm3000::Dwm3000Node(rclcpp::NodeOptions().parameter_overrides(
          {{"ports", std::vector<std::string>{}},
           {"modules.addresses", std::vector<std::int64_t>{0x10, 0x11}},
           {"modules.vehicle_ids", std::vector<std::int64_t>{0}},
           {"modules.tag_indices", std::vector<std::int64_t>{0, 1}}})),
      std::invalid_argument);
  rclcpp::shutdown();
}

}  // namespace
