// Register-level drivers for common hobby IMUs on the Pi's I2C bus.
//
// Supported: MPU-6050 / 6500 / 9250 / 9255 (GY-521, GY-9250 boards) and ICM-20948.
// Each driver returns (accel m/s^2, gyro rad/s) in the chip's own axes; the URDF
// joint for imu_link carries the mounting rotation. Another chip needs one more
// ImuDriver subclass and a probe in openImu().
#ifndef SCOUT_BASE__IMU_DRIVERS_HPP_
#define SCOUT_BASE__IMU_DRIVERS_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace scout_base
{

class I2cError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// /dev/i2c-N. Every call throws I2cError when the device doesn't answer.
class I2cBus
{
public:
  explicit I2cBus(int bus);
  ~I2cBus();
  I2cBus(const I2cBus &) = delete;
  I2cBus & operator=(const I2cBus &) = delete;

  void writeByte(int addr, uint8_t reg, uint8_t value);
  uint8_t readByte(int addr, uint8_t reg);
  std::vector<uint8_t> readBlock(int addr, uint8_t reg, size_t n);
  bool present(int addr);  // something acknowledges a read at this address

private:
  int fd_ = -1;
};

struct ImuSample
{
  std::array<double, 3> accel;  // m/s^2
  std::array<double, 3> gyro;   // rad/s
};

class ImuDriver
{
public:
  virtual ~ImuDriver() = default;
  virtual ImuSample read() = 0;
};

// Finds and configures an IMU at address (0: try 0x68 and 0x69). Fills
// description ("MPU-6050 at 0x68"). Throws std::runtime_error with a wiring
// hint when nothing supported answers.
std::unique_ptr<ImuDriver> openImu(
  I2cBus & bus, int address, double rate_hz, int gyro_dps, int accel_g, int dlpf,
  std::string & description);

}  // namespace scout_base

#endif  // SCOUT_BASE__IMU_DRIVERS_HPP_
