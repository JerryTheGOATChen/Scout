// Serial protocol between the Pi and the Uno firmware (see docs/PROTOCOL.md).
//
// Frames are ASCII lines: $<body>*<XX>\n where XX is the XOR of the body's
// bytes in hex. No ROS includes, so the bring-up tool (scout_hw) can use it
// without a ROS graph.
#ifndef SCOUT_BASE__PROTOCOL_HPP_
#define SCOUT_BASE__PROTOCOL_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace scout_base::protocol
{

constexpr int kProtocolVersion = 1;
constexpr int kNumIr = 5;  // left, middle, right, front-left corner, front-right corner

enum IrClass : uint8_t {IR_FLOOR = 0, IR_LINE = 1, IR_VOID = 2, IR_DARK = 3};

constexpr uint16_t FLAG_DROP = 1u << 0;
constexpr uint16_t FLAG_FWD_BLOCKED = 1u << 1;
constexpr uint16_t FLAG_WATCHDOG = 1u << 2;
constexpr uint16_t FLAG_ESTOP = 1u << 3;
constexpr uint16_t FLAG_OVERRIDE = 1u << 4;
constexpr uint16_t FLAG_SONAR_BLOCK = 1u << 5;
constexpr uint16_t FLAG_LOW_BATT = 1u << 6;
constexpr uint16_t FLAG_CRIT_BATT = 1u << 7;
constexpr uint16_t FLAG_LINE = 1u << 8;
constexpr uint16_t FLAG_BUTTON = 1u << 9;
constexpr uint16_t FLAG_RX_ERROR = 1u << 10;

constexpr int MF_INVERT_LEFT = 1;
constexpr int MF_INVERT_RIGHT = 2;
constexpr int MF_SWAP_SIDES = 4;
constexpr int MF_SWAP_PWM = 8;

const char * irName(int ir_class);

// Firmware config keys, by the ROS parameter name that sets each one.
const std::vector<std::pair<std::string, std::string>> & configKeys();
// The firmware key for a parameter name, or "" if it isn't a firmware setting.
std::string configKey(const std::string & param_name);

class ProtocolError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

struct Telemetry
{
  int64_t mcu_ms = 0;
  std::array<int, kNumIr> ir_raw{};       // corners are 0 when not fitted
  std::array<uint8_t, kNumIr> ir_class{};
  uint16_t flags = 0;
  int pwm_left = 0;
  int pwm_right = 0;
  int vbat_mv = 0;  // 0 when the kit can't measure it

  bool has(uint16_t flag) const {return (flags & flag) != 0;}
  std::vector<std::string> flagNames() const;
};

struct SonarReading
{
  int64_t mcu_ms = 0;
  double angle_rad = 0.0;          // + is left of straight ahead
  std::optional<double> range_m;   // empty: no echo
};

struct Hello
{
  std::string version;
  int protocol = 0;
  int profile = 0;
  bool analog_ir = false;
  bool has_vbat = false;
  bool has_button = false;
  bool corner_ir = false;
};

struct ConfigEcho
{
  std::string key;
  int value = 0;
};

struct McuWarning
{
  int code = 0;
  std::string text() const;
};

using Message = std::variant<Telemetry, SonarReading, Hello, ConfigEcho, McuWarning>;

uint8_t checksum(std::string_view body);
// A complete frame for a body like "M,100,-50", newline included.
std::string frame(const std::string & body);

std::string motorCommand(int left, int right);
std::string sonarSweep(int center_deg, int half_width_deg, int step_deg);
std::string configCommand(const std::string & key, int value);
std::string overrideCommand(int ms);
std::string estopCommand(bool on);
std::string queryCommand();

// Parses one line (without the newline). Throws ProtocolError.
Message parseLine(std::string_view line);

// One-line description of a message, for the bring-up tool.
std::string describe(const Message & msg);

// Splits a byte stream into lines, dropping anything before the last '$'.
class LineAssembler
{
public:
  static constexpr size_t kMaxLine = 128;
  std::vector<std::string> feed(const char * data, size_t n);
  std::vector<std::string> feed(std::string_view data) {return feed(data.data(), data.size());}

private:
  std::string buf_;
};

}  // namespace scout_base::protocol

#endif  // SCOUT_BASE__PROTOCOL_HPP_
