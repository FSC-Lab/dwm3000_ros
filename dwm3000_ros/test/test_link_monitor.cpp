#include <gtest/gtest.h>

#include <chrono>
#include <limits>

#include "dwm3000_ros/link_monitor.hpp"

namespace {

using dwm3000::LinkMonitor;
using std::chrono::milliseconds;
using std::chrono::seconds;

const LinkMonitor::Time kStart{seconds(100)};
constexpr double kNoPower = std::numeric_limits<double>::quiet_NaN();

TEST(LinkMonitor, FirstRangeLossAndReturnGiveOneMessageEach) {
  LinkMonitor link;
  EXPECT_FALSE(link.checkLost(kStart, seconds(1)));

  EXPECT_EQ(link.addRange(kStart, 4.2, kNoPower), "first range, 4.200 m");
  EXPECT_FALSE(link.addRange(kStart + milliseconds(50), 4.2, kNoPower));
  EXPECT_FALSE(link.checkLost(kStart + milliseconds(1050), seconds(1)));

  link.addFailure("no_response");
  EXPECT_EQ(link.checkLost(kStart + milliseconds(1100), seconds(1)),
            "no range for 1.0 s (last failure: no_response)");
  EXPECT_FALSE(link.checkLost(kStart + seconds(3), seconds(1)));

  EXPECT_EQ(link.addRange(kStart + milliseconds(3550), 4.2, kNoPower),
            "ranges again after 3.5 s");
  EXPECT_FALSE(link.addRange(kStart + milliseconds(3600), 4.2, kNoPower));
}

TEST(LinkMonitor, LossWithoutAFailureGivesNoCause) {
  LinkMonitor link;
  link.addFailure("no_response");
  link.addRange(kStart, 1.0, kNoPower);
  EXPECT_EQ(link.checkLost(kStart + seconds(2), seconds(1)),
            "no range for 1.0 s");
}

TEST(LinkMonitor, SummaryGivesRateSuccessRangeAndPower) {
  LinkMonitor link;
  for (int i = 0; i < 100; ++i) {
    const auto now = kStart + milliseconds(50 * i);
    link.addRequest(now);
    link.addRange(now, i % 2 == 0 ? 0.74 : 0.76, -83.2);
  }
  EXPECT_EQ(link.summary(kStart + seconds(5)),
            "20.0 Hz, 100 of 100 ok, range 0.750 m, std 0.010 m, "
            "first path -83 dBm");
}

TEST(LinkMonitor, SummaryGivesTheCausesOfTheFailures) {
  LinkMonitor link;
  for (int i = 0; i < 10; ++i) {
    link.addRequest(kStart);
  }
  for (int i = 0; i < 7; ++i) {
    link.addFailure("no_response");
  }
  link.addFailure("timeout");
  link.addRange(kStart, 12.0, kNoPower);
  link.addRange(kStart, 12.0, kNoPower);
  EXPECT_EQ(link.summary(kStart + seconds(5)),
            "0.4 Hz, 2 of 10 ok (7 no_response, 1 timeout), range 12.000 m, "
            "std 0.000 m");
}

TEST(LinkMonitor, SummaryStartsAgainAndIsEmptyWithoutRequests) {
  LinkMonitor link;
  EXPECT_FALSE(link.summary(kStart));
  link.addRequest(kStart);
  link.addFailure("no_response");
  EXPECT_EQ(link.summary(kStart + seconds(5)),
            "0.0 Hz, 0 of 1 ok (1 no_response)");
  EXPECT_FALSE(link.summary(kStart + seconds(10)));
}

}  // namespace
