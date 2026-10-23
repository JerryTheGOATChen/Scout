#include "scout_base/imu_drivers.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <thread>
#include <utility>

namespace scout_base
{

namespace
{

constexpr double kG = 9.80665;

// Addresses of chips we can't drive, so we can say what we found.
const std::pair<int, const char *> kKnownOthers[] = {
  {0x28, "BNO055 (or BNO08x)"}, {0x29, "BNO055"}, {0x4A, "BNO08x"}, {0x4B, "BNO08x"},
  {0x6A, "LSM6DS3/LSM6DSOX"}, {0x6B, "LSM6DS3/LSM6DSOX"},
};

int16_t s16(uint8_t hi, uint8_t lo)
{
  return static_cast<int16_t>(static_cast<uint16_t>((hi << 8) | lo));
}

void sleepS(double s)
{
  std::this_thread::sleep_for(std::chrono::duration<double>(s));
}

int gyroFs(int dps)
{
  switch (dps) {
    case 250: return 0;
    case 500: return 1;
    case 1000: return 2;
    case 2000: return 3;
    default: throw std::invalid_argument("gyro_range_dps must be 250, 500, 1000 or 2000");
  }
}

int accelFs(int g)
{
  switch (g) {
    case 2: return 0;
    case 4: return 1;
    case 8: return 2;
    case 16: return 3;
    default: throw std::invalid_argument("accel_range_g must be 2, 4, 8 or 16");
  }
}

std::string hex(int addr)
{
  char b[8];
  std::snprintf(b, sizeof(b), "0x%02X", addr);
  return b;
}

// MPU-6050/6500/9250/9255: identical accel/gyro registers.
class MpuFamily : public ImuDriver
{
public:
  static std::optional<std::string> probe(I2cBus & bus, int addr)
  {
    static const std::map<uint8_t, const char *> ids = {
      {0x68, "MPU-6050"}, {0x70, "MPU-6500"}, {0x71, "MPU-9250"}, {0x73, "MPU-9255"},
      {0x72, "MPU-6050 clone"}, {0x98, "MPU-6500 clone"}};
    try {
      const auto it = ids.find(bus.readByte(addr, 0x75));  // WHO_AM_I
      if (it != ids.end()) {return std::string(it->second);}
    } catch (const I2cError &) {
    }
    return std::nullopt;
  }

  MpuFamily(I2cBus & bus, int addr, double rate_hz, int gyro_dps, int accel_g, int dlpf)
  : bus_(bus), addr_(addr)
  {
    const int fs = gyroFs(gyro_dps), afs = accelFs(accel_g);
    gyro_scale_ = (1.0 / (131.0 / (1 << fs))) * M_PI / 180.0;
    accel_scale_ = kG / (16384.0 / (1 << afs));
    bus_.writeByte(addr, 0x6B, 0x80);  // reset
    sleepS(0.1);
    bus_.writeByte(addr, 0x6B, 0x01);  // wake, clock from the gyro PLL
    sleepS(0.05);
    bus_.writeByte(addr, 0x1A, dlpf & 0x07);  // digital low-pass (3: ~44 Hz)
    const int div = std::max(0, static_cast<int>(std::lround(1000.0 / rate_hz)) - 1);
    bus_.writeByte(addr, 0x19, static_cast<uint8_t>(div));  // 1 kHz / (1+div)
    bus_.writeByte(addr, 0x1B, static_cast<uint8_t>(fs << 3));
    bus_.writeByte(addr, 0x1C, static_cast<uint8_t>(afs << 3));
  }

  ImuSample read() override
  {
    const auto d = bus_.readBlock(addr_, 0x3B, 14);
    ImuSample s;
    for (int i = 0; i < 3; ++i) {
      s.accel[i] = s16(d[2 * i], d[2 * i + 1]) * accel_scale_;
      s.gyro[i] = s16(d[8 + 2 * i], d[9 + 2 * i]) * gyro_scale_;
    }
    return s;
  }

private:
  I2cBus & bus_;
  int addr_;
  double gyro_scale_, accel_scale_;
};

// ICM-20948 accel/gyro (the magnetometer is ignored).
class Icm20948 : public ImuDriver
{
public:
  static std::optional<std::string> probe(I2cBus & bus, int addr)
  {
    try {
      bus.writeByte(addr, 0x7F, 0);
      if (bus.readByte(addr, 0x00) == 0xEA) {return std::string("ICM-20948");}
    } catch (const I2cError &) {
    }
    return std::nullopt;
  }

  Icm20948(I2cBus & bus, int addr, double rate_hz, int gyro_dps, int accel_g, int dlpf)
  : bus_(bus), addr_(addr)
  {
    const int fs = gyroFs(gyro_dps), afs = accelFs(accel_g);
    gyro_scale_ = (1.0 / (131.0 / (1 << fs))) * M_PI / 180.0;
    accel_scale_ = kG / (16384.0 / (1 << afs));
    bank(0);
    bus_.writeByte(addr, 0x06, 0x80);  // reset
    sleepS(0.1);
    bank(0);
    bus_.writeByte(addr, 0x06, 0x01);  // auto clock
    bus_.writeByte(addr, 0x07, 0x00);  // accel + gyro on
    sleepS(0.05);
    bank(2);
    const int div = std::max(0, static_cast<int>(std::lround(1125.0 / rate_hz)) - 1);
    const auto gyro_cfg = static_cast<uint8_t>(((dlpf & 7) << 3) | (fs << 1) | 1);
    const auto accel_cfg = static_cast<uint8_t>(((dlpf & 7) << 3) | (afs << 1) | 1);
    bus_.writeByte(addr, 0x00, static_cast<uint8_t>(div));  // GYRO_SMPLRT_DIV
    bus_.writeByte(addr, 0x01, gyro_cfg);                   // GYRO_CONFIG_1
    bus_.writeByte(addr, 0x10, 0);                          // ACCEL_SMPLRT_DIV_1
    bus_.writeByte(addr, 0x11, static_cast<uint8_t>(div));  // ACCEL_SMPLRT_DIV_2
    bus_.writeByte(addr, 0x14, accel_cfg);                  // ACCEL_CONFIG
    bank(0);
  }

  ImuSample read() override
  {
    const auto d = bus_.readBlock(addr_, 0x2D, 12);
    ImuSample s;
    for (int i = 0; i < 3; ++i) {
      s.accel[i] = s16(d[2 * i], d[2 * i + 1]) * accel_scale_;
      s.gyro[i] = s16(d[6 + 2 * i], d[7 + 2 * i]) * gyro_scale_;
    }
    return s;
  }

private:
  void bank(int b) {bus_.writeByte(addr_, 0x7F, static_cast<uint8_t>(b << 4));}

  I2cBus & bus_;
  int addr_;
  double gyro_scale_, accel_scale_;
};

}  // namespace

I2cBus::I2cBus(int bus)
{
  const std::string path = "/dev/i2c-" + std::to_string(bus);
  fd_ = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
  if (fd_ < 0) {
    throw I2cError(path + ": " + std::strerror(errno) +
            " (I2C enabled in config.txt? user in the i2c group?)");
  }
}

I2cBus::~I2cBus()
{
  if (fd_ >= 0) {::close(fd_);}
}

void I2cBus::writeByte(int addr, uint8_t reg, uint8_t value)
{
  uint8_t buf[2] = {reg, value};
  i2c_msg msg{static_cast<uint16_t>(addr), 0, 2, buf};
  i2c_rdwr_ioctl_data x{&msg, 1};
  if (::ioctl(fd_, I2C_RDWR, &x) < 0) {
    throw I2cError("I2C write to " + hex(addr) + ": " + std::strerror(errno));
  }
}

uint8_t I2cBus::readByte(int addr, uint8_t reg)
{
  return readBlock(addr, reg, 1)[0];
}

std::vector<uint8_t> I2cBus::readBlock(int addr, uint8_t reg, size_t n)
{
  std::vector<uint8_t> out(n);
  // register address, then a repeated start and the read
  i2c_msg msgs[2] = {
    {static_cast<uint16_t>(addr), 0, 1, &reg},
    {static_cast<uint16_t>(addr), I2C_M_RD, static_cast<uint16_t>(n), out.data()}};
  i2c_rdwr_ioctl_data x{msgs, 2};
  if (::ioctl(fd_, I2C_RDWR, &x) < 0) {
    throw I2cError("I2C read from " + hex(addr) + ": " + std::strerror(errno));
  }
  return out;
}

bool I2cBus::present(int addr)
{
  uint8_t b = 0;
  i2c_msg msg{static_cast<uint16_t>(addr), I2C_M_RD, 1, &b};
  i2c_rdwr_ioctl_data x{&msg, 1};
  return ::ioctl(fd_, I2C_RDWR, &x) >= 0;
}

std::unique_ptr<ImuDriver> openImu(
  I2cBus & bus, int address, double rate_hz, int gyro_dps, int accel_g, int dlpf,
  std::string & description)
{
  const std::vector<int> candidates = address ? std::vector<int>{address} :
    std::vector<int>{0x68, 0x69};
  for (int addr : candidates) {
    if (auto name = MpuFamily::probe(bus, addr)) {
      description = *name + " at " + hex(addr);
      return std::make_unique<MpuFamily>(bus, addr, rate_hz, gyro_dps, accel_g, dlpf);
    }
    if (auto name = Icm20948::probe(bus, addr)) {
      description = *name + " at " + hex(addr);
      return std::make_unique<Icm20948>(bus, addr, rate_hz, gyro_dps, accel_g, dlpf);
    }
  }
  std::string found;
  for (const auto & [addr, name] : kKnownOthers) {
    if (bus.present(addr)) {
      found += (found.empty() ? "" : ", ") + hex(addr) + " (" + name + ")";
    }
  }
  const std::string hint = !found.empty() ?
    "; found " + found + ", which needs a different driver" :
    "; nothing answered at 0x68/0x69: check wiring (SDA=GPIO2 pin 3, SCL=GPIO3 pin 5, 3.3V)";
  throw std::runtime_error("no supported IMU" + hint);
}

}  // namespace scout_base
