#ifndef DWM3000_ROS_SERIAL_PORT_HPP_
#define DWM3000_ROS_SERIAL_PORT_HPP_

#include <sys/types.h>

#include <cstdint>
#include <span>
#include <string>

namespace dwm3000 {

// A serial port in raw 8N1 mode without flow control (POSIX).
//
// The object is not thread-safe. One thread can read while a different
// thread writes, but open and close must not occur at the same time as a
// read or a write.
class SerialPort {
 public:
  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  // Opens `path` at `baud`. Returns an empty string, or the cause of the
  // failure.
  std::string open(const std::string& path, int baud);

  void close();

  [[nodiscard]] bool isOpen() const { return fd_ >= 0; }

  // Waits a maximum of `timeout_ms` for data. Returns the number of bytes
  // read, 0 after a timeout, or -1 if the port failed or was removed.
  ssize_t read(std::span<std::uint8_t> buf, int timeout_ms);

  // Writes all of `data`. Returns false if the port failed or stayed full
  // for `timeout_ms`.
  bool write(std::span<const std::uint8_t> data, int timeout_ms = 100);

 private:
  int fd_ = -1;
};

}  // namespace dwm3000

#endif  // DWM3000_ROS_SERIAL_PORT_HPP_
