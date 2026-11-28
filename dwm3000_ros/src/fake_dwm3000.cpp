// A software UWB module for tests of the driver without hardware.
//
//   fake_dwm3000 --link /tmp/uwb0 --address 0x10 --range 4.2 --sigma 0.05
//
// Then give /tmp/uwb0 to the `ports` parameter of the driver.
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
    "                    [--fail P] [--corrupt P] [--silent P]\n";
}  // namespace

int main(int argc, char** argv) {
  dwm3000::FakeDevice::Options opts;
  double range = 5.0;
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
    } else {
      std::fputs(kUsage, stderr);
      return 2;
    }
  }
  opts.range = [range](std::uint16_t) { return range; };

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
