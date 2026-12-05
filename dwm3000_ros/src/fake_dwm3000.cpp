// A software UWB module for tests of the driver without hardware.
//
//   fake_dwm3000 --link /tmp/uwb0 --address 0x10 --range 4.2 --sigma 0.05
//
// Then give /tmp/uwb0 to the `ports` parameter of the driver.
//
// --orbit R,D,H,W gives the range of a vehicle that flies a circle of
// radius R [m] at the height H [m] with the angular rate W [rad/s] around
// the origin, to a ground antenna at the distance D [m] from the origin. The
// angle of the vehicle is W times the time of the system clock, thus a
// second program can publish the same motion.
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "dwm3000_ros/fake_device.hpp"

namespace {
volatile std::sig_atomic_t g_stop = 0;
void OnSignal(int /*signal*/) { g_stop = 1; }

const char* const kUsage =
    "usage: fake_dwm3000 [--link PATH] [--address N] [--range M] [--sigma M]\n"
    "                    [--fail P] [--corrupt P] [--silent P]\n"
    "                    [--orbit R,D,H,W]\n";
}  // namespace

int main(int argc, char** argv) {
  dwm3000::FakeDevice::Options opts;
  double range = 5.0;
  double orbit[4] = {0.0, 0.0, 0.0, 0.0};
  bool has_orbit = false;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (i + 1 >= argc) {
      std::fputs(kUsage, stderr);
      return 2;
    }
    const char* value = argv[++i];
    if (key == "--link") {
      opts.link = value;
    } else if (key == "--address") {
      opts.address =
          static_cast<std::uint16_t>(std::strtoul(value, nullptr, 0));
    } else if (key == "--range") {
      range = std::atof(value);
    } else if (key == "--sigma") {
      opts.sigma = std::atof(value);
    } else if (key == "--fail") {
      opts.fail_prob = std::atof(value);
    } else if (key == "--corrupt") {
      opts.corrupt_prob = std::atof(value);
    } else if (key == "--silent") {
      opts.silent_prob = std::atof(value);
    } else if (key == "--orbit") {
      if (std::sscanf(value, "%lf,%lf,%lf,%lf", &orbit[0], &orbit[1], &orbit[2],
                      &orbit[3]) != 4) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      has_orbit = true;
    } else {
      std::fputs(kUsage, stderr);
      return 2;
    }
  }
  if (has_orbit) {
    const double r = orbit[0];
    const double d = orbit[1];
    const double h = orbit[2];
    const double w = orbit[3];
    opts.range = [=](std::uint16_t) {
      const double t = std::chrono::duration<double>(
                           std::chrono::system_clock::now().time_since_epoch())
                           .count();
      return std::sqrt(r * r + d * d - 2.0 * r * d * std::cos(w * t) + h * h);
    };
  } else {
    opts.range = [range](std::uint16_t) { return range; };
  }

  dwm3000::FakeDevice device(opts);
  std::printf("fake module 0x%02X on %s\n", opts.address,
              device.path().c_str());
  std::fflush(stdout);

  std::signal(SIGINT, OnSignal);
  std::signal(SIGTERM, OnSignal);
  while (g_stop == 0) {
    timespec nap{0, 100'000'000};
    nanosleep(&nap, nullptr);
  }
  return 0;
}
