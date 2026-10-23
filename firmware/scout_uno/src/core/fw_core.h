// Scout firmware core: everything the Uno decides, with no Arduino calls.
//
// The sketch (scout_uno.ino) reads the pins, hands the readings to Core::step()
// and writes the outputs back to the pins. The same file compiles on a PC,
// where the simulator (scout_sim) and the unit tests drive it, so the reflexes
// you test in simulation are the ones that run on the robot.
//
// Wire protocol (115200 8N1, one frame per line):
//   $<body>*<XX>\n   XX = XOR of every byte of <body>, two uppercase hex digits
//   !<body>\n        host->MCU only, no checksum (for typing in a serial monitor)
// See docs/PROTOCOL.md for every message.
#ifndef SCOUT_FW_CORE_H_
#define SCOUT_FW_CORE_H_

#include <stddef.h>
#include <stdint.h>

namespace scout_fw
{

static const uint8_t kProtocolVersion = 1;
#define SCOUT_FW_VERSION "1.0.0"

enum IrClass : uint8_t
{
  IR_FLOOR = 0,  // light floor under the sensor
  IR_LINE = 1,   // dark tape (analog sensors only)
  IR_VOID = 2,   // nothing reflects: drop-off or lifted (analog sensors only)
  IR_DARK = 3,   // digital sensors: tape OR drop-off, they can't tell which
};

enum Flag : uint16_t
{
  FLAG_DROP = 1u << 0,         // a sensor sees VOID or DARK (debounced)
  FLAG_FWD_BLOCKED = 1u << 1,  // forward wheel commands are being zeroed
  FLAG_WATCHDOG = 1u << 2,     // no motor command from the host recently
  FLAG_ESTOP = 1u << 3,        // e-stop latched (host command or button)
  FLAG_OVERRIDE = 1u << 4,     // IR reflex suspended by the host ($O)
  FLAG_SONAR_BLOCK = 1u << 5,  // sonar sees something very close ahead
  FLAG_LOW_BATT = 1u << 6,
  FLAG_CRIT_BATT = 1u << 7,    // motors disabled
  FLAG_LINE = 1u << 8,         // a sensor sees LINE (analog sensors only)
  FLAG_BUTTON = 1u << 9,       // button held
  FLAG_RX_ERROR = 1u << 10,    // a bad frame arrived in the last second
};

enum MotorFlag : uint8_t
{
  MF_INVERT_LEFT = 1,   // left wheels spin backward when told forward
  MF_INVERT_RIGHT = 2,
  MF_SWAP_SIDES = 4,    // the "left" channel drives the right wheels
  MF_SWAP_PWM = 8,      // L298N: the two enable (speed) pins are crossed
};

// Line sensors: 0 left, 1 middle, 2 right (the kit's module), then the
// optional corner sensors 3 front-left, 4 front-right (docs/HARDWARE.md).
static const uint8_t kNumIr = 5;

struct Features
{
  bool analog_ir;     // V4 (ITR20001, analog) vs V2/V3 (comparator, digital)
  bool has_vbat;      // battery voltage divider on an analog pin
  bool has_button;
  bool corner_ir;     // two extra digital IR modules at the front corners
};

struct Inputs
{
  uint32_t now_ms;
  uint16_t ir_raw[kNumIr];  // 0..1023 analog, 0/1 digital, 0 if absent
  int32_t sonar_echo_us;  // -1 nothing new, 0 no echo (timeout), >0 echo width
  uint16_t vbat_mv;       // 0 when not measured
  bool button_pressed;
};

struct Outputs
{
  int16_t pwm_left;   // -255..255, positive drives forward
  int16_t pwm_right;
  uint8_t servo_deg;  // servo command, 0..180
  bool trigger_ping;  // fire the ultrasonic trigger now
  bool led;
};

struct Config
{
  uint16_t watchdog_ms;
  uint16_t ramp_pwm_per_s;
  uint8_t motor_flags;
  bool ir_reflex;
  uint8_t ir_dark_level;       // digital: the pin level that means "dark"
  uint8_t corner_dark_level;   // same for the corner modules (TCRT5000 boards: 1)
  uint16_t ir_line_threshold;  // analog: raw >= this is LINE
  uint16_t ir_void_threshold;  // analog: raw >= this is VOID
  uint16_t ir_debounce_ms;
  uint16_t sonar_stop_mm;      // 0 disables the sonar reflex
  uint8_t servo_center;        // servo command that points the sonar forward
  int8_t servo_sign;           // +1 if a bigger servo command turns it left
  uint8_t creep_pwm;           // PWM cap while the IR reflex is overridden
  uint16_t vbat_low_mv;
  uint16_t vbat_crit_mv;
  uint8_t max_pwm;
};

class Core
{
public:
  static const uint8_t kRxSize = 72;
  static const uint16_t kTxSize = 320;  // fits the full reply to $Q
  static const uint16_t kTelemetryPeriodMs = 20;
  static const uint16_t kIrClearMs = 50;       // a drop clears after this long on floor
  static const uint16_t kOverrideMaxMs = 3000;
  static const uint8_t kMinPingPeriodMs = 40;  // HC-SR04 needs ~38 ms between pings
  static const uint8_t kPingTimeoutMs = 40;
  static const int8_t kSonarMaxAngle = 80;

  void begin(uint8_t profile, const Features & features, uint32_t now_ms);
  void feed(char c);
  void step(const Inputs & in, Outputs & out);

  uint16_t txAvailable() const;
  uint16_t readTx(char * buf, uint16_t max);

  const Config & config() const {return cfg_;}
  uint16_t flags() const {return flags_;}
  uint8_t irClass(uint8_t i) const {return ir_class_[i];}

private:
  void defaults();
  void handleLine();
  void handleCommand(char ** fields, uint8_t n);
  bool setConfig(const char * key, long value);
  void sendConfig(const char * only_key);
  void sendHello();
  void emit(const char * body);
  void warn(uint8_t code);
  void txPut(char c);

  void updateIr(const Inputs & in);
  void updateSonar(const Inputs & in, Outputs & out);
  void updateBattery(const Inputs & in);
  void updateButton(const Inputs & in);
  void updateMotors(Outputs & out);
  void sendTelemetry();
  uint8_t sweepAngleCount() const;
  int16_t sweepAngle(uint8_t idx) const;
  uint8_t servoCommand(int16_t angle_deg) const;

  Config cfg_;
  Features features_;
  uint8_t profile_;
  uint32_t now_;
  uint32_t last_step_;
  uint16_t flags_;

  // host link
  char rx_[kRxSize];
  uint8_t rx_len_;
  bool rx_active_;
  bool rx_overflow_;
  uint32_t last_rx_error_;
  bool have_rx_error_;
  char tx_[kTxSize];
  uint16_t tx_head_;
  uint16_t tx_tail_;
  uint32_t last_telemetry_;

  // motors
  int16_t target_l_;
  int16_t target_r_;
  int32_t cur_l_milli_;  // ramped output, in 1/1000 PWM
  int32_t cur_r_milli_;
  bool have_cmd_;
  uint32_t last_cmd_;
  uint32_t override_until_;
  bool estop_;

  // IR
  uint8_t ir_class_[kNumIr];
  uint16_t ir_raw_[kNumIr];
  bool ir_drop_[kNumIr];
  bool ir_line_[kNumIr];
  uint32_t ir_bad_since_[kNumIr];
  uint32_t ir_good_since_[kNumIr];
  bool ir_bad_timing_[kNumIr];
  bool ir_good_timing_[kNumIr];

  // sonar
  int8_t sweep_center_;
  uint8_t sweep_half_;
  uint8_t sweep_step_;
  uint8_t sweep_idx_;
  int8_t sweep_dir_;
  int16_t sonar_angle_;
  uint8_t sonar_state_;  // 0 moving, 1 waiting for echo
  uint32_t settle_until_;
  uint32_t last_ping_;
  uint16_t last_close_mm_;
  uint32_t last_close_time_;
  bool sonar_block_;
  uint32_t sonar_block_until_;

  // battery / button
  uint32_t vbat_filt_;  // mV * 16
  uint32_t low_since_;
  uint32_t crit_since_;
  bool low_timing_;
  bool crit_timing_;
  bool low_batt_;
  bool crit_batt_;
  bool button_last_;
  uint32_t button_changed_;
};

}  // namespace scout_fw

#endif  // SCOUT_FW_CORE_H_
