#include "fw_core.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace scout_fw
{

namespace
{
inline int32_t iabs(int32_t v) {return v < 0 ? -v : v;}
inline bool elapsed(uint32_t now, uint32_t since, uint32_t ms) {return (uint32_t)(now - since) >= ms;}
inline int hexval(char c)
{
  if (c >= '0' && c <= '9') {return c - '0';}
  if (c >= 'A' && c <= 'F') {return c - 'A' + 10;}
  if (c >= 'a' && c <= 'f') {return c - 'a' + 10;}
  return -1;
}

// Moves cur toward target. Speeding up is limited by step; slowing down and
// stopping happen at once (braking is never rate limited).
int32_t rampToward(int32_t cur, int32_t target, int32_t step)
{
  if (target == 0) {return 0;}
  if ((cur > 0 && target < 0) || (cur < 0 && target > 0)) {cur = 0;}
  if (iabs(target) <= iabs(cur)) {return target;}
  if (target > cur) {return (cur + step < target) ? cur + step : target;}
  return (cur - step > target) ? cur - step : target;
}

const char * const kKeys[] = {
  "WDG", "RMP", "FLG", "IRE", "IRP", "IRL", "IRV", "IRT",
  "SON", "SCN", "SSG", "CRP", "VLO", "VCR", "MXP", "IRC"};
const uint8_t kNumKeys = sizeof(kKeys) / sizeof(kKeys[0]);
}  // namespace

void Core::defaults()
{
  cfg_.watchdog_ms = 300;
  cfg_.ramp_pwm_per_s = 1500;
  cfg_.motor_flags = 0;
  cfg_.ir_reflex = true;
  cfg_.ir_dark_level = 0;  // ELEGOO V2/V3 line module pulls its output LOW over black
  cfg_.corner_dark_level = 1;  // TCRT5000 boards pull LOW when they see the floor
  cfg_.ir_line_threshold = 250;  // ELEGOO V4 firmware: 250..850 is the line
  cfg_.ir_void_threshold = 950;  // ELEGOO V4 firmware: >950 on all three = lifted
  cfg_.ir_debounce_ms = 4;
  cfg_.sonar_stop_mm = 60;
  cfg_.servo_center = 90;
  cfg_.servo_sign = 1;
  cfg_.creep_pwm = 130;
  cfg_.vbat_low_mv = 6800;
  cfg_.vbat_crit_mv = 6200;
  cfg_.max_pwm = 255;
}

void Core::begin(uint8_t profile, const Features & features, uint32_t now_ms)
{
  memset(this, 0, sizeof(*this));
  profile_ = profile;
  features_ = features;
  defaults();
  now_ = now_ms;
  last_step_ = now_ms;
  last_telemetry_ = now_ms;
  last_cmd_ = now_ms;
  override_until_ = now_ms;
  sweep_dir_ = 1;
  sweep_step_ = 15;
  sonar_angle_ = 0;
  settle_until_ = now_ms + 300;  // let the servo reach center after power-up
  last_ping_ = now_ms;
  button_changed_ = now_ms;
  sendHello();
}

// ---------------------------------------------------------------- host link

void Core::txPut(char c)
{
  uint16_t next = (uint16_t)((tx_head_ + 1) % kTxSize);
  if (next == tx_tail_) {return;}  // full: drop rather than block the control loop
  tx_[tx_head_] = c;
  tx_head_ = next;
}

uint16_t Core::txAvailable() const
{
  return (uint16_t)((tx_head_ + kTxSize - tx_tail_) % kTxSize);
}

uint16_t Core::readTx(char * buf, uint16_t max)
{
  uint16_t n = 0;
  while (n < max && tx_tail_ != tx_head_) {
    buf[n++] = tx_[tx_tail_];
    tx_tail_ = (uint16_t)((tx_tail_ + 1) % kTxSize);
  }
  return n;
}

void Core::emit(const char * body)
{
  // Only emit whole frames: a half-written line would cost the host a
  // checksum error and look like a link problem.
  uint16_t len = (uint16_t)strlen(body);
  uint16_t free_space = (uint16_t)(kTxSize - 1 - txAvailable());
  if ((uint16_t)(len + 5) > free_space) {return;}
  uint8_t cs = 0;
  txPut('$');
  for (uint16_t i = 0; i < len; ++i) {
    cs ^= (uint8_t)body[i];
    txPut(body[i]);
  }
  static const char hex[] = "0123456789ABCDEF";
  txPut('*');
  txPut(hex[cs >> 4]);
  txPut(hex[cs & 0x0F]);
  txPut('\n');
}

void Core::warn(uint8_t code)
{
  char buf[8];
  snprintf(buf, sizeof(buf), "W,%u", (unsigned)code);
  emit(buf);
  if (code == 1 || code == 2) {
    have_rx_error_ = true;
    last_rx_error_ = now_;
  }
}

void Core::sendHello()
{
  char buf[40];
  unsigned feat = (features_.analog_ir ? 1u : 0u) | (features_.has_vbat ? 2u : 0u) |
    (features_.has_button ? 4u : 0u) | (features_.corner_ir ? 8u : 0u);
  snprintf(
    buf, sizeof(buf), "H,%s,%u,%u,%u", SCOUT_FW_VERSION, (unsigned)kProtocolVersion,
    (unsigned)profile_, feat);
  emit(buf);
}

void Core::feed(char c)
{
  if (c == '$' || c == '!') {
    if (rx_active_ && rx_len_ > 0) {warn(2);}  // previous frame never ended
    rx_active_ = true;
    rx_overflow_ = false;
    rx_len_ = 0;
    rx_[rx_len_++] = c;
    return;
  }
  if (!rx_active_) {return;}  // noise between frames
  if (c == '\r') {return;}
  if (c == '\n') {
    if (rx_overflow_) {
      warn(1);
    } else {
      rx_[rx_len_] = '\0';
      handleLine();
    }
    rx_active_ = false;
    rx_len_ = 0;
    return;
  }
  if (rx_len_ >= kRxSize - 1) {
    rx_overflow_ = true;
    return;
  }
  rx_[rx_len_++] = c;
}

void Core::handleLine()
{
  const bool checked = rx_[0] == '$';
  char * body = rx_ + 1;
  char * star = strchr(body, '*');
  if (checked) {
    if (star == NULL || strlen(star) < 3) {
      warn(2);
      return;
    }
    uint8_t cs = 0;
    for (char * p = body; p < star; ++p) {cs ^= (uint8_t)*p;}
    int hi = hexval(star[1]);
    int lo = hexval(star[2]);
    if (hi < 0 || lo < 0 || (uint8_t)((hi << 4) | lo) != cs) {
      warn(2);
      return;
    }
  }
  if (star != NULL) {*star = '\0';}

  char * fields[6];
  uint8_t n = 0;
  char * p = body;
  while (n < 6) {
    fields[n++] = p;
    char * comma = strchr(p, ',');
    if (comma == NULL) {break;}
    *comma = '\0';
    p = comma + 1;
  }
  handleCommand(fields, n);
}

void Core::handleCommand(char ** f, uint8_t n)
{
  if (f[0][0] == '\0' || f[0][1] != '\0') {
    warn(3);
    return;
  }
  const char type = f[0][0];
  switch (type) {
    case 'M': {
        if (n != 3) {
          warn(4);
          return;
        }
        long l = strtol(f[1], NULL, 10);
        long r = strtol(f[2], NULL, 10);
        const long m = cfg_.max_pwm;
        target_l_ = (int16_t)(l > m ? m : (l < -m ? -m : l));
        target_r_ = (int16_t)(r > m ? m : (r < -m ? -m : r));
        have_cmd_ = true;
        last_cmd_ = now_;
        return;
      }
    case 'S': {
        if (n != 4) {
          warn(4);
          return;
        }
        long c = strtol(f[1], NULL, 10);
        long h = strtol(f[2], NULL, 10);
        long s = strtol(f[3], NULL, 10);
        if (c > kSonarMaxAngle) {c = kSonarMaxAngle;}
        if (c < -kSonarMaxAngle) {c = -kSonarMaxAngle;}
        if (h < 0) {h = 0;}
        if (h > kSonarMaxAngle) {h = kSonarMaxAngle;}
        if (s < 5) {s = 5;}
        if (s > 90) {s = 90;}
        sweep_center_ = (int8_t)c;
        sweep_half_ = (uint8_t)h;
        sweep_step_ = (uint8_t)s;
        sweep_idx_ = 0;
        sweep_dir_ = 1;
        return;
      }
    case 'C': {
        if (n != 3) {
          warn(4);
          return;
        }
        if (!setConfig(f[1], strtol(f[2], NULL, 10))) {
          warn(4);
          return;
        }
        sendConfig(f[1]);
        return;
      }
    case 'O': {
        if (n != 2) {
          warn(4);
          return;
        }
        long ms = strtol(f[1], NULL, 10);
        if (ms < 0) {ms = 0;}
        if (ms > kOverrideMaxMs) {ms = kOverrideMaxMs;}
        override_until_ = now_ + (uint32_t)ms;
        return;
      }
    case 'E': {
        if (n != 2) {
          warn(4);
          return;
        }
        estop_ = strtol(f[1], NULL, 10) != 0;
        return;
      }
    case 'Q':
      sendHello();
      sendConfig(NULL);
      return;
    default:
      warn(3);
  }
}

bool Core::setConfig(const char * key, long v)
{
  if (!strcmp(key, "WDG")) {
    if (v < 50 || v > 5000) {return false;}
    cfg_.watchdog_ms = (uint16_t)v;
  } else if (!strcmp(key, "RMP")) {
    if (v < 100 || v > 20000) {return false;}
    cfg_.ramp_pwm_per_s = (uint16_t)v;
  } else if (!strcmp(key, "FLG")) {
    if (v < 0 || v > 15) {return false;}
    cfg_.motor_flags = (uint8_t)v;
  } else if (!strcmp(key, "IRE")) {
    cfg_.ir_reflex = v != 0;
  } else if (!strcmp(key, "IRP")) {
    if (v != 0 && v != 1) {return false;}
    cfg_.ir_dark_level = (uint8_t)v;
  } else if (!strcmp(key, "IRL")) {
    if (v < 1 || v > 1023) {return false;}
    cfg_.ir_line_threshold = (uint16_t)v;
  } else if (!strcmp(key, "IRV")) {
    if (v < 1 || v > 1023) {return false;}
    cfg_.ir_void_threshold = (uint16_t)v;
  } else if (!strcmp(key, "IRT")) {
    if (v < 0 || v > 200) {return false;}
    cfg_.ir_debounce_ms = (uint16_t)v;
  } else if (!strcmp(key, "SON")) {
    if (v < 0 || v > 500) {return false;}
    cfg_.sonar_stop_mm = (uint16_t)v;
  } else if (!strcmp(key, "SCN")) {
    if (v < 0 || v > 180) {return false;}
    cfg_.servo_center = (uint8_t)v;
  } else if (!strcmp(key, "SSG")) {
    if (v != 1 && v != -1) {return false;}
    cfg_.servo_sign = (int8_t)v;
  } else if (!strcmp(key, "CRP")) {
    if (v < 0 || v > 255) {return false;}
    cfg_.creep_pwm = (uint8_t)v;
  } else if (!strcmp(key, "VLO")) {
    if (v < 0 || v > 30000) {return false;}
    cfg_.vbat_low_mv = (uint16_t)v;
  } else if (!strcmp(key, "VCR")) {
    if (v < 0 || v > 30000) {return false;}
    cfg_.vbat_crit_mv = (uint16_t)v;
  } else if (!strcmp(key, "MXP")) {
    if (v < 0 || v > 255) {return false;}
    cfg_.max_pwm = (uint8_t)v;
  } else if (!strcmp(key, "IRC")) {
    if (v != 0 && v != 1) {return false;}
    cfg_.corner_dark_level = (uint8_t)v;
  } else {
    return false;
  }
  return true;
}

void Core::sendConfig(const char * only_key)
{
  for (uint8_t i = 0; i < kNumKeys; ++i) {
    const char * k = kKeys[i];
    if (only_key != NULL && strcmp(k, only_key) != 0) {continue;}
    long v = 0;
    switch (i) {
      case 0: v = cfg_.watchdog_ms; break;
      case 1: v = cfg_.ramp_pwm_per_s; break;
      case 2: v = cfg_.motor_flags; break;
      case 3: v = cfg_.ir_reflex ? 1 : 0; break;
      case 4: v = cfg_.ir_dark_level; break;
      case 5: v = cfg_.ir_line_threshold; break;
      case 6: v = cfg_.ir_void_threshold; break;
      case 7: v = cfg_.ir_debounce_ms; break;
      case 8: v = cfg_.sonar_stop_mm; break;
      case 9: v = cfg_.servo_center; break;
      case 10: v = cfg_.servo_sign; break;
      case 11: v = cfg_.creep_pwm; break;
      case 12: v = cfg_.vbat_low_mv; break;
      case 13: v = cfg_.vbat_crit_mv; break;
      case 14: v = cfg_.max_pwm; break;
      case 15: v = cfg_.corner_dark_level; break;
    }
    char buf[20];
    snprintf(buf, sizeof(buf), "K,%s,%ld", k, v);
    emit(buf);
  }
}

// ---------------------------------------------------------------- control

void Core::updateIr(const Inputs & in)
{
  const uint8_t n = features_.corner_ir ? kNumIr : 3;
  for (uint8_t i = 0; i < n; ++i) {
    const uint16_t raw = in.ir_raw[i];
    uint8_t cls;
    if (i >= 3) {
      cls = (raw ? 1 : 0) == cfg_.corner_dark_level ? IR_DARK : IR_FLOOR;
    } else if (features_.analog_ir) {
      cls = raw >= cfg_.ir_void_threshold ? IR_VOID :
        (raw >= cfg_.ir_line_threshold ? IR_LINE : IR_FLOOR);
    } else {
      cls = (raw ? 1 : 0) == cfg_.ir_dark_level ? IR_DARK : IR_FLOOR;
    }
    ir_raw_[i] = raw;
    ir_class_[i] = cls;

    // Debounce: a drop must persist ir_debounce_ms to count, and the floor
    // must persist kIrClearMs to clear it, so a sensor flickering on the
    // edge of a step keeps the robot stopped.
    const bool bad = cls == IR_VOID || cls == IR_DARK;
    if (bad) {
      ir_good_timing_[i] = false;
      if (!ir_bad_timing_[i]) {
        ir_bad_timing_[i] = true;
        ir_bad_since_[i] = now_;
      }
      if (elapsed(now_, ir_bad_since_[i], cfg_.ir_debounce_ms)) {ir_drop_[i] = true;}
    } else {
      ir_bad_timing_[i] = false;
      if (!ir_good_timing_[i]) {
        ir_good_timing_[i] = true;
        ir_good_since_[i] = now_;
      }
      if (elapsed(now_, ir_good_since_[i], kIrClearMs)) {ir_drop_[i] = false;}
    }
    ir_line_[i] = cls == IR_LINE;
  }
}

uint8_t Core::sweepAngleCount() const
{
  if (sweep_half_ == 0) {return 1;}
  return (uint8_t)(2 * sweep_half_ / sweep_step_ + 1);
}

int16_t Core::sweepAngle(uint8_t idx) const
{
  if (sweep_half_ == 0) {return sweep_center_;}
  int16_t a = (int16_t)(sweep_center_ - sweep_half_ + idx * sweep_step_);
  if (a > kSonarMaxAngle) {a = kSonarMaxAngle;}
  if (a < -kSonarMaxAngle) {a = -kSonarMaxAngle;}
  return a;
}

uint8_t Core::servoCommand(int16_t angle_deg) const
{
  int16_t s = (int16_t)(cfg_.servo_center + cfg_.servo_sign * angle_deg);
  if (s < 0) {s = 0;}
  if (s > 180) {s = 180;}
  return (uint8_t)s;
}

void Core::updateSonar(const Inputs & in, Outputs & out)
{
  out.trigger_ping = false;
  if (sonar_state_ == 1) {
    int32_t echo = in.sonar_echo_us;
    const bool timed_out = elapsed(now_, last_ping_, kPingTimeoutMs);
    if (echo < 0 && !timed_out) {
      out.servo_deg = servoCommand(sonar_angle_);
      return;
    }
    uint32_t mm = 0;
    if (echo > 0) {
      mm = ((uint32_t)echo * 1715UL) / 10000UL;  // 343 m/s, there and back
      if (mm < 20 || mm > 4000) {mm = 0;}
    }
    char buf[32];
    snprintf(
      buf, sizeof(buf), "R,%lu,%d,%u", (unsigned long)now_, (int)(sonar_angle_ * 100),
      (unsigned)mm);
    emit(buf);
    if (mm > 0 && sonar_angle_ >= -20 && sonar_angle_ <= 20) {
      last_close_mm_ = (uint16_t)mm;
      last_close_time_ = now_;
    }

    // next angle: ping-pong across the sweep
    const uint8_t count = sweepAngleCount();
    if (count <= 1) {
      sweep_idx_ = 0;
    } else {
      if (sweep_idx_ >= count - 1) {sweep_dir_ = -1;}
      if (sweep_idx_ == 0) {sweep_dir_ = 1;}
      if (sweep_idx_ >= count) {sweep_idx_ = (uint8_t)(count - 1);}
      sweep_idx_ = (uint8_t)(sweep_idx_ + sweep_dir_);
    }
    const int16_t next = sweepAngle(sweep_idx_);
    const int16_t delta = (int16_t)iabs(next - sonar_angle_);
    // SG90: ~0.1 s per 60 deg unloaded; 3 ms/deg plus margin for the echo to die
    settle_until_ = now_ + 15u + 3u * (uint32_t)delta;
    sonar_angle_ = next;
    sonar_state_ = 0;
  }
  if (sonar_state_ == 0) {
    if (sweep_idx_ >= sweepAngleCount()) {sweep_idx_ = 0;}
    const int16_t want = sweepAngle(sweep_idx_);
    if (want != sonar_angle_) {
      // sweep changed by the host mid-move
      settle_until_ = now_ + 15u + 3u * (uint32_t)iabs(want - sonar_angle_);
      sonar_angle_ = want;
    }
    if ((int32_t)(now_ - settle_until_) >= 0 && elapsed(now_, last_ping_, kMinPingPeriodMs)) {
      out.trigger_ping = true;
      last_ping_ = now_;
      sonar_state_ = 1;
    }
  }
  out.servo_deg = servoCommand(sonar_angle_);

  // Sonar reflex: something within sonar_stop_mm straight ahead.
  if (cfg_.sonar_stop_mm > 0 && last_close_mm_ > 0 && !elapsed(now_, last_close_time_, 150) &&
    last_close_mm_ < cfg_.sonar_stop_mm)
  {
    sonar_block_until_ = now_ + 300;
  }
  sonar_block_ = (int32_t)(sonar_block_until_ - now_) > 0;
}

void Core::updateBattery(const Inputs & in)
{
  if (!features_.has_vbat || in.vbat_mv < 1000) {
    low_batt_ = crit_batt_ = false;
    return;
  }
  if (vbat_filt_ == 0) {
    vbat_filt_ = (uint32_t)in.vbat_mv * 16u;
  } else {
    vbat_filt_ = vbat_filt_ - vbat_filt_ / 16u + in.vbat_mv;  // ~16-sample average
  }
  const uint32_t mv = vbat_filt_ / 16u;
  if (mv < cfg_.vbat_low_mv) {
    if (!low_timing_) {
      low_timing_ = true;
      low_since_ = now_;
    }
    if (elapsed(now_, low_since_, 2000)) {low_batt_ = true;}
  } else if (mv > cfg_.vbat_low_mv + 150u) {
    low_timing_ = false;
    low_batt_ = false;
  }
  if (mv < cfg_.vbat_crit_mv) {
    if (!crit_timing_) {
      crit_timing_ = true;
      crit_since_ = now_;
    }
    if (elapsed(now_, crit_since_, 2000)) {crit_batt_ = true;}
  } else {
    crit_timing_ = false;  // a critical battery stays latched until reset
  }
}

void Core::updateButton(const Inputs & in)
{
  if (!features_.has_button) {return;}
  if (in.button_pressed != button_last_ && elapsed(now_, button_changed_, 50)) {
    button_last_ = in.button_pressed;
    button_changed_ = now_;
    if (button_last_) {estop_ = !estop_;}  // press toggles the e-stop
  }
}

void Core::updateMotors(Outputs & out)
{
  const uint32_t dt = now_ - last_step_;
  int32_t tl = target_l_;
  int32_t tr = target_r_;

  const bool watchdog = !have_cmd_ || elapsed(now_, last_cmd_, cfg_.watchdog_ms);
  const bool override_on = (int32_t)(override_until_ - now_) > 0;
  bool drop_any = false;
  bool line_any = false;
  for (uint8_t i = 0; i < kNumIr; ++i) {
    drop_any = drop_any || ir_drop_[i];
    line_any = line_any || ir_line_[i];
  }
  const bool drop_block = cfg_.ir_reflex && drop_any && !override_on;
  const bool fwd_blocked = drop_block || sonar_block_;

  if (watchdog || estop_ || crit_batt_) {tl = tr = 0;}
  if (fwd_blocked) {
    if (tl > 0) {tl = 0;}
    if (tr > 0) {tr = 0;}
  }
  if (override_on) {
    const int32_t c = cfg_.creep_pwm;
    if (tl > c) {tl = c;}
    if (tl < -c) {tl = -c;}
    if (tr > c) {tr = c;}
    if (tr < -c) {tr = -c;}
  }

  const int32_t step = (int32_t)cfg_.ramp_pwm_per_s * (int32_t)(dt > 100 ? 100 : dt);
  cur_l_milli_ = rampToward(cur_l_milli_, tl * 1000, step);
  cur_r_milli_ = rampToward(cur_r_milli_, tr * 1000, step);
  out.pwm_left = (int16_t)(cur_l_milli_ / 1000);
  out.pwm_right = (int16_t)(cur_r_milli_ / 1000);

  uint16_t f = 0;
  if (drop_any) {f |= FLAG_DROP;}
  if (fwd_blocked) {f |= FLAG_FWD_BLOCKED;}
  if (watchdog) {f |= FLAG_WATCHDOG;}
  if (estop_) {f |= FLAG_ESTOP;}
  if (override_on) {f |= FLAG_OVERRIDE;}
  if (sonar_block_) {f |= FLAG_SONAR_BLOCK;}
  if (low_batt_) {f |= FLAG_LOW_BATT;}
  if (crit_batt_) {f |= FLAG_CRIT_BATT;}
  if (line_any) {f |= FLAG_LINE;}
  if (button_last_) {f |= FLAG_BUTTON;}
  if (have_rx_error_ && !elapsed(now_, last_rx_error_, 1000)) {f |= FLAG_RX_ERROR;}
  flags_ = f;

  // Status LED: solid = e-stop, fast blink = blocked, slow blink = no host.
  if (estop_) {
    out.led = true;
  } else if (fwd_blocked) {
    out.led = (now_ / 60u) % 2u;
  } else if (watchdog) {
    out.led = (now_ / 500u) % 2u;
  } else {
    out.led = (now_ % 1000u) < 80u;  // short heartbeat
  }
}

void Core::sendTelemetry()
{
  unsigned cls = 0;
  for (uint8_t i = 0; i < kNumIr; ++i) {cls |= (unsigned)ir_class_[i] << (2 * i);}
  const unsigned vbat = features_.has_vbat ? (unsigned)(vbat_filt_ / 16u) : 0u;
  char buf[96];  // longest real line is ~63 chars; sized for the types so GCC can prove it fits
  snprintf(
    buf, sizeof(buf), "T,%lu,%u,%u,%u,%u,%u,%u,%u,%d,%d,%u", (unsigned long)now_,
    (unsigned)ir_raw_[0], (unsigned)ir_raw_[1], (unsigned)ir_raw_[2], (unsigned)ir_raw_[3],
    (unsigned)ir_raw_[4], cls, (unsigned)flags_, (int)(cur_l_milli_ / 1000),
    (int)(cur_r_milli_ / 1000), vbat);
  emit(buf);
}

void Core::step(const Inputs & in, Outputs & out)
{
  now_ = in.now_ms;
  updateIr(in);
  updateSonar(in, out);
  updateBattery(in);
  updateButton(in);
  updateMotors(out);
  last_step_ = now_;
  if (elapsed(now_, last_telemetry_, kTelemetryPeriodMs)) {
    last_telemetry_ = now_;
    sendTelemetry();
  }
}

}  // namespace scout_fw
