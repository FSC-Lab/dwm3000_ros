#include "dwm3000_ros/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace dwm3000 {

namespace {

bool ToSpeed(int baud, speed_t& speed) {
  switch (baud) {
    case 9600:
      speed = B9600;
      return true;
    case 19200:
      speed = B19200;
      return true;
    case 38400:
      speed = B38400;
      return true;
    case 57600:
      speed = B57600;
      return true;
    case 115200:
      speed = B115200;
      return true;
    case 230400:
      speed = B230400;
      return true;
    case 460800:
      speed = B460800;
      return true;
    case 921600:
      speed = B921600;
      return true;
    default:
      return false;
  }
}

std::string Failure(const std::string& what) {
  return what + ": " + std::strerror(errno);
}

}  // namespace

SerialPort::~SerialPort() { close(); }

std::string SerialPort::open(const std::string& path, int baud) {
  close();
  speed_t speed;
  if (!ToSpeed(baud, speed)) {
    return "baud rate " + std::to_string(baud) + " is not supported";
  }

  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    return Failure("open " + path);
  }

  termios tio{};
  std::string error;
  if (::ioctl(fd, TIOCEXCL) != 0) {
    error = Failure("lock " + path);
  } else if (::tcgetattr(fd, &tio) != 0) {
    error = Failure("tcgetattr " + path);
  } else {
    ::cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CSTOPB | CRTSCTS);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    ::cfsetispeed(&tio, speed);
    ::cfsetospeed(&tio, speed);
    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
      error = Failure("tcsetattr " + path);
    }
  }
  if (!error.empty()) {
    ::close(fd);
    return error;
  }
  ::tcflush(fd, TCIOFLUSH);
  fd_ = fd;
  return {};
}

void SerialPort::close() {
  if (fd_ >= 0) {
    ::ioctl(fd_, TIOCNXCL);
    ::close(fd_);
    fd_ = -1;
  }
}

ssize_t SerialPort::read(std::span<std::uint8_t> buf, int timeout_ms) {
  pollfd pfd{fd_, POLLIN, 0};
  const int ready = ::poll(&pfd, 1, timeout_ms);
  if (ready < 0) {
    return errno == EINTR ? 0 : -1;
  }
  if (ready == 0) {
    return 0;
  }
  if ((pfd.revents & POLLIN) == 0) {
    return -1;
  }
  const ssize_t n = ::read(fd_, buf.data(), buf.size());
  if (n > 0) {
    return n;
  }
  if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
    return 0;
  }
  // A readable port without data is a port that was removed.
  return -1;
}

bool SerialPort::write(std::span<const std::uint8_t> data, int timeout_ms) {
  while (!data.empty()) {
    const ssize_t n = ::write(fd_, data.data(), data.size());
    if (n > 0) {
      data = data.subspan(static_cast<std::size_t>(n));
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EINTR) {
      return false;
    }
    pollfd pfd{fd_, POLLOUT, 0};
    if (::poll(&pfd, 1, timeout_ms) <= 0 || (pfd.revents & POLLOUT) == 0) {
      return false;
    }
  }
  return true;
}

}  // namespace dwm3000
