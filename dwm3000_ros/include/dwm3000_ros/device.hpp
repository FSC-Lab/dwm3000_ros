#ifndef DWM3000_ROS_DEVICE_HPP_
#define DWM3000_ROS_DEVICE_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <span>
#include <string>
#include <thread>

#include "dwm3000_ros/serial_port.hpp"
#include "dwm3000_ros/wire.hpp"

namespace dwm3000 {

// The serial link to one UWB module.
//
// A thread of the object opens the port, reads the frames and opens the port
// again after a failure. The callbacks run on that thread.
class Device {
 public:
  struct Options {
    std::string port;
    int baud = 115200;
    // Time between two tries to open the port [s].
    double reconnect_period = 1.0;
  };

  struct Callbacks {
    // Host clock [ns]; gives the arrival time of the frames.
    std::function<std::int64_t()> now_ns;
    // One valid frame and the host time after the read that completed it.
    std::function<void(const Frame&, std::int64_t rx_ns)> on_frame;
    // A change of the link. `what` is the cause when the link is down.
    std::function<void(bool up, const std::string& what)> on_link;
  };

  Device(Options opts, Callbacks cbs);
  ~Device();

  Device(const Device&) = delete;
  Device& operator=(const Device&) = delete;

  // Stops the thread. No callback runs after the return of this function.
  // Call it before the objects that the callbacks use go away.
  void stop();

  // Sends one frame. Returns false if the port is not open or the write
  // failed. Any thread can call this function.
  bool send(std::span<const std::uint8_t> frame);

  [[nodiscard]] bool connected() const { return connected_; }
  [[nodiscard]] std::uint64_t bad_frames() const { return bad_frames_; }
  [[nodiscard]] std::uint64_t connections() const { return connections_; }
  [[nodiscard]] const Options& options() const { return opts_; }

 private:
  void run();

  Options opts_;
  Callbacks cbs_;
  SerialPort port_;
  std::mutex port_mutex_;  // Guards open, close and write.
  std::atomic<bool> connected_{false};
  std::atomic<std::uint64_t> bad_frames_{0};
  std::atomic<std::uint64_t> connections_{0};

  std::mutex stop_mutex_;
  std::condition_variable stop_cv_;
  bool stop_ = false;
  std::thread thread_;
};

}  // namespace dwm3000

#endif  // DWM3000_ROS_DEVICE_HPP_
