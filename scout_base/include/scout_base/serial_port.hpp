// Minimal POSIX serial port: raw 8N1, exclusive, reads with a timeout.
#ifndef SCOUT_BASE__SERIAL_PORT_HPP_
#define SCOUT_BASE__SERIAL_PORT_HPP_

#include <cstddef>
#include <stdexcept>
#include <string>

namespace scout_base
{

class SerialError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort() {close();}
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  // Opens and configures the port; throws SerialError. With exclusive, a
  // second program opening the same port fails instead of stealing bytes.
  void open(const std::string & path, int baud, bool exclusive = true);
  void close();
  bool isOpen() const {return fd_ >= 0;}

  // Waits up to timeout_ms for data; returns the bytes read (0 on timeout).
  // Throws SerialError when the device goes away.
  size_t read(char * buf, size_t max, int timeout_ms);
  // Writes everything; throws SerialError.
  void write(const std::string & data);
  void flushInput();

private:
  int fd_ = -1;
};

}  // namespace scout_base

#endif  // SCOUT_BASE__SERIAL_PORT_HPP_
