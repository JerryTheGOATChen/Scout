#include "scout_base/serial_port.hpp"

#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <thread>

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

std::string readSysfs(const std::string & file)
{
  std::ifstream in(file);
  std::string v;
  in >> v;
  return v;
}

// The Holtek HT42B534 USB chip on some ELEGOO UNO R3 boards stops passing
// data from the board once its port has been closed and opened again (on a
// Pi 5 and under WSL alike; Windows' own driver copes). A USB reset brings it
// back, so do one before every open. Other chips are left alone. Needs write
// access to the USB device node (scripts/99-scout.rules); skipped without it.
void resetQuirkyUsbBridge(const std::string & path)
{
  char tty[PATH_MAX];
  if (!::realpath(path.c_str(), tty)) {return;}
  const char * name = std::strrchr(tty, '/');
  char dev[PATH_MAX];
  const std::string link = std::string("/sys/class/tty") + (name ? name : "") + "/device";
  if (!::realpath(link.c_str(), dev)) {return;}
  std::string usb = dev;
  while (usb.size() > 1 && readSysfs(usb + "/idVendor").empty()) {
    usb.erase(usb.rfind('/'));
  }
  if (readSysfs(usb + "/idVendor") != "04d9" || readSysfs(usb + "/idProduct") != "b534") {return;}
  char node[32];
  std::snprintf(node, sizeof(node), "/dev/bus/usb/%03d/%03d",
    std::atoi(readSysfs(usb + "/busnum").c_str()), std::atoi(readSysfs(usb + "/devnum").c_str()));
  const int fd = ::open(node, O_WRONLY | O_CLOEXEC);
  if (fd < 0) {return;}
  ::ioctl(fd, USBDEVFS_RESET, 0);
  ::close(fd);
  // cdc_acm keeps the tty through the reset; give the chip a moment to settle
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  for (int i = 0; i < 50 && ::access(path.c_str(), F_OK) != 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

}  // namespace

void SerialPort::open(const std::string & path, int baud, bool exclusive)
{
  close();
  resetQuirkyUsbBridge(path);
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
