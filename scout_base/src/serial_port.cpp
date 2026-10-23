#include "scout_base/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace scout_base
{

namespace
{

speed_t baudConstant(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw SerialError("unsupported baud rate " + std::to_string(baud));
  }
}

std::string errnoText(const std::string & what)
{
  return what + ": " + std::strerror(errno);
}

}  // namespace

void SerialPort::open(const std::string & path, int baud, bool exclusive)
{
  close();
  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {throw SerialError(errnoText(path));}
  if (exclusive && ::flock(fd, LOCK_EX | LOCK_NB) != 0) {
    const std::string msg = errnoText(path + " is in use by another program");
    ::close(fd);
    throw SerialError(msg);
  }
  termios tio{};
  if (::tcgetattr(fd, &tio) != 0) {
    const std::string msg = errnoText(path + ": not a serial port");
    ::close(fd);
    throw SerialError(msg);
  }
  ::cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cflag &= ~(CSTOPB | CRTSCTS);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  const speed_t speed = baudConstant(baud);
  ::cfsetispeed(&tio, speed);
  ::cfsetospeed(&tio, speed);
  if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
    const std::string msg = errnoText(path + ": cannot configure");
    ::close(fd);
    throw SerialError(msg);
  }
  fd_ = fd;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

size_t SerialPort::read(char * buf, size_t max, int timeout_ms)
{
  if (fd_ < 0) {throw SerialError("port not open");}
  pollfd p{fd_, POLLIN, 0};
  const int r = ::poll(&p, 1, timeout_ms);
  if (r < 0) {
    if (errno == EINTR) {return 0;}
    throw SerialError(errnoText("poll"));
  }
  if (r == 0) {return 0;}
  if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
    throw SerialError("device disconnected");
  }
  const ssize_t n = ::read(fd_, buf, max);
  if (n < 0) {
    if (errno == EAGAIN || errno == EINTR) {return 0;}
    throw SerialError(errnoText("read"));
  }
  if (n == 0) {
    // poll said readable but nothing came: the USB device went away
    throw SerialError("device disconnected");
  }
  return static_cast<size_t>(n);
}

void SerialPort::write(const std::string & data)
{
  if (fd_ < 0) {throw SerialError("port not open");}
  size_t done = 0;
  int stalls = 0;
  while (done < data.size()) {
    const ssize_t n = ::write(fd_, data.data() + done, data.size() - done);
    if (n > 0) {
      done += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EINTR) {throw SerialError(errnoText("write"));}
    if (++stalls > 50) {throw SerialError("write timed out");}
    pollfd p{fd_, POLLOUT, 0};
    ::poll(&p, 1, 2);
  }
}

void SerialPort::flushInput()
{
  if (fd_ >= 0) {::tcflush(fd_, TCIFLUSH);}
}

}  // namespace scout_base
