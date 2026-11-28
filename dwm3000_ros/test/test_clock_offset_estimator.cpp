#include <gtest/gtest.h>

#include <cstdint>
#include <random>

#include "dwm3000_ros/clock_offset_estimator.hpp"

namespace {

using dwm3000::ClockOffsetEstimator;

constexpr std::int64_t kMs = 1'000'000;
constexpr std::int64_t kS = 1'000'000'000;

TEST(ClockOffsetEstimator, NotConvergedBeforeEnoughSamples) {
  ClockOffsetEstimator est;
  EXPECT_FALSE(est.converged());
  for (int i = 0; i < 19; ++i) {
    est.update(1000 * kS + i * 50 * kMs, i * 50 * kMs);
  }
  EXPECT_FALSE(est.converged());
  est.update(1000 * kS + 19 * 50 * kMs, 19 * 50 * kMs);
  EXPECT_TRUE(est.converged());
}

TEST(ClockOffsetEstimator, FindsTheSmallestDelayInJitter) {
  ClockOffsetEstimator est;
  std::mt19937 rng(7);
  std::uniform_int_distribution<std::int64_t> jitter(1 * kMs, 16 * kMs);
  const std::int64_t offset = 1'700'000'000 * kS;
  for (int i = 0; i < 400; ++i) {
    const std::int64_t device = 5 * kS + i * 50 * kMs;
    est.update(device + offset + jitter(rng), device);
  }
  const std::int64_t error = est.toHost(0) - offset;
  // The smallest transport delay (1 ms) stays in the estimate.
  EXPECT_GE(error, 1 * kMs);
  EXPECT_LT(error, 3 * kMs);
}

TEST(ClockOffsetEstimator, FollowsTheDriftOfTheModuleClock) {
  ClockOffsetEstimator est;
  std::mt19937 rng(7);
  std::uniform_int_distribution<std::int64_t> jitter(0, 4 * kMs);
  // The module clock is slow by 50 ppm for 10 minutes.
  const double drift = 50e-6;
  std::int64_t true_offset = 0;
  for (int i = 0; i < 12000; ++i) {
    const std::int64_t device = i * 50 * kMs;
    true_offset = 100 * kS + static_cast<std::int64_t>(drift * device);
    est.update(device + true_offset + jitter(rng), device);
  }
  const std::int64_t error = est.offset_ns() - true_offset;
  EXPECT_GE(error, 0);
  EXPECT_LT(error, 1 * kMs);
}

TEST(ClockOffsetEstimator, StartsAgainWhenTheModuleRestarts) {
  ClockOffsetEstimator est;
  for (int i = 0; i < 100; ++i) {
    est.update(500 * kS + i * 50 * kMs, 400 * kS + i * 50 * kMs);
  }
  ASSERT_TRUE(est.converged());
  // The module clock goes back to zero.
  est.update(600 * kS, 1 * kS);
  EXPECT_FALSE(est.converged());
  EXPECT_EQ(est.offset_ns(), 599 * kS);
}

TEST(ClockOffsetEstimator, StartsAgainAfterAStepOfTheHostClock) {
  ClockOffsetEstimator est;
  int i = 0;
  for (; i < 100; ++i) {
    est.update(100 * kS + i * 50 * kMs, i * 50 * kMs);
  }
  // The host clock steps forward by one hour.
  for (int k = 0; k < 40; ++k, ++i) {
    est.update(3700 * kS + i * 50 * kMs, i * 50 * kMs);
  }
  EXPECT_TRUE(est.converged());
  EXPECT_EQ(est.offset_ns(), 3700 * kS);
}

TEST(ClockOffsetEstimator, OneLateFrameDoesNotMoveTheEstimate) {
  ClockOffsetEstimator est;
  for (int i = 0; i < 100; ++i) {
    est.update(100 * kS + i * 50 * kMs, i * 50 * kMs);
  }
  est.update(100 * kS + 100 * 50 * kMs + 2 * kS, 100 * 50 * kMs);
  EXPECT_LT(est.offset_ns() - 100 * kS, 20'000);
}

}  // namespace
