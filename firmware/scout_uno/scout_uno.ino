// Scout: low-level controller for an ELEGOO Smart Robot Car + Raspberry Pi 5.
//
// The Uno does only what has to be fast or has to keep working when the Pi
// is busy or dead:
//   - drives the motors from the Pi's "$M" commands (ramped, rate-checked)
//   - stops forward motion within a few ms when a line sensor sees a drop-off
//   - stops the motors if the Pi goes quiet (watchdog)
//   - sweeps the ultrasonic sensor on its servo and reports every ping
//   - streams the line sensors, flags and applied PWM to the Pi at 50 Hz
// All of the decisions live in src/core/fw_core.cpp, which also runs inside
// the simulator; this file only touches pins.
//
// Select the kit in src/profiles.h (3 = V2/V3/V3 Plus, 4 = V4).
// Unplug the Bluetooth module: it shares the serial pins with USB.

#include <Arduino.h>
#include <Servo.h>

#include "src/core/fw_core.h"
#include "src/profiles.h"

static scout_fw::Core core;
static Servo sonar_servo;
static uint8_t last_servo = 255;

// ---------------------------------------------------------------- ultrasonic
// The echo pulse is timed with a pin-change interrupt so a ping never blocks
// the loop (pulseIn() would stall it for up to 38 ms).
static volatile uint8_t echo_state = 0;  // 0 idle, 1 wait rise, 2 wait fall, 3 done
static volatile uint32_t echo_rise_us = 0;
static volatile uint32_t echo_width_us = 0;
static uint32_t ping_start_us = 0;

ISR(ECHO_PCINT_VECT) {
  const uint32_t t = micros();
  const bool high = digitalRead(PIN_ECHO) == HIGH;
  if (high && echo_state == 1) {
    echo_rise_us = t;
    echo_state = 2;
  } else if (!high && echo_state == 2) {
    echo_width_us = t - echo_rise_us;
    echo_state = 3;
  }
}

static void triggerPing() {
  noInterrupts();
  echo_state = 1;
  interrupts();
  ping_start_us = micros();
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
}

static int32_t takeEcho() {
  noInterrupts();
  const uint8_t st = echo_state;
  const uint32_t w = echo_width_us;
  interrupts();
  if (st == 3) {
    echo_state = 0;
    return w > 0 ? (int32_t)w : 1;
  }
  if ((st == 1 || st == 2) && (uint32_t)(micros() - ping_start_us) > 30000UL) {
    echo_state = 0;
    return 0;  // nothing came back within ~5 m
  }
  return -1;
}

// ---------------------------------------------------------------- motors

#if defined(SCOUT_DRIVER_L298N)
static void driveChannel(uint8_t en, uint8_t a, uint8_t b, uint8_t fwd_a, int16_t pwm) {
  if (pwm == 0) {
    // EN high with both inputs low shorts the motor: a fast stop, which
    // matters at a drop-off.
    digitalWrite(a, LOW);
    digitalWrite(b, LOW);
    analogWrite(en, 255);
    return;
  }
  const bool fwd = pwm > 0;
  digitalWrite(a, fwd ? fwd_a : !fwd_a);
  digitalWrite(b, fwd ? !fwd_a : fwd_a);
  analogWrite(en, fwd ? pwm : -pwm);
}
#endif

static void applyMotors(int16_t left, int16_t right, uint8_t flags) {
  if (flags & scout_fw::MF_INVERT_LEFT) {left = -left;}
  if (flags & scout_fw::MF_INVERT_RIGHT) {right = -right;}
  if (flags & scout_fw::MF_SWAP_SIDES) {
    const int16_t t = left;
    left = right;
    right = t;
  }
#if defined(SCOUT_DRIVER_L298N)
  const bool swap_pwm = flags & scout_fw::MF_SWAP_PWM;
  driveChannel(swap_pwm ? PIN_CH2_EN : PIN_CH1_EN, PIN_CH1_A, PIN_CH1_B, CH1_FWD_A, left);
  driveChannel(swap_pwm ? PIN_CH1_EN : PIN_CH2_EN, PIN_CH2_A, PIN_CH2_B, CH2_FWD_A, right);
#else
  // TB6612: PWM low with opposite inputs is a short brake.
  digitalWrite(PIN_MOTOR_STBY, HIGH);
  digitalWrite(PIN_LEFT_DIR, left >= 0 ? HIGH : LOW);
  analogWrite(PIN_LEFT_PWM, left >= 0 ? left : -left);
  digitalWrite(PIN_RIGHT_DIR, right >= 0 ? HIGH : LOW);
  analogWrite(PIN_RIGHT_PWM, right >= 0 ? right : -right);
#endif
}

// ---------------------------------------------------------------- sensors

static void readIr(uint16_t raw[scout_fw::kNumIr]) {
#if defined(PIN_IR_CL) && defined(PIN_IR_CR)
  raw[3] = digitalRead(PIN_IR_CL);
  raw[4] = digitalRead(PIN_IR_CR);
#else
  raw[3] = raw[4] = 0;
#endif
#if SCOUT_ANALOG_IR
  raw[0] = analogRead(PIN_IR_L);
  raw[1] = analogRead(PIN_IR_M);
  raw[2] = analogRead(PIN_IR_R);
#else
  raw[0] = digitalRead(PIN_IR_L);
  raw[1] = digitalRead(PIN_IR_M);
  raw[2] = digitalRead(PIN_IR_R);
#endif
}

static uint16_t readVbatMv() {
#if defined(PIN_VBAT)
  return (uint16_t)(((uint32_t)analogRead(PIN_VBAT) * VBAT_MV_PER_COUNT_X100) / 100UL);
#else
  return 0;
#endif
}

static bool readButton() {
#if SCOUT_HAS_BUTTON
  return digitalRead(PIN_BUTTON) == LOW;
#else
  return false;
#endif
}

// ---------------------------------------------------------------- main

void setup() {
#if defined(SCOUT_DRIVER_L298N)
  pinMode(PIN_CH1_EN, OUTPUT);
  pinMode(PIN_CH1_A, OUTPUT);
  pinMode(PIN_CH1_B, OUTPUT);
  pinMode(PIN_CH2_EN, OUTPUT);
  pinMode(PIN_CH2_A, OUTPUT);
  pinMode(PIN_CH2_B, OUTPUT);
#else
  pinMode(PIN_MOTOR_STBY, OUTPUT);
  pinMode(PIN_LEFT_PWM, OUTPUT);
  pinMode(PIN_LEFT_DIR, OUTPUT);
  pinMode(PIN_RIGHT_PWM, OUTPUT);
  pinMode(PIN_RIGHT_DIR, OUTPUT);
#endif
  applyMotors(0, 0, 0);

#if !SCOUT_ANALOG_IR
  pinMode(PIN_IR_L, INPUT);
  pinMode(PIN_IR_M, INPUT);
  pinMode(PIN_IR_R, INPUT);
#endif
#if defined(PIN_IR_CL) && defined(PIN_IR_CR)
  pinMode(PIN_IR_CL, INPUT);
  pinMode(PIN_IR_CR, INPUT);
#endif
#if SCOUT_HAS_BUTTON
  pinMode(PIN_BUTTON, INPUT_PULLUP);
#endif
#if defined(PIN_LED)
  pinMode(PIN_LED, OUTPUT);
#endif

  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  *digitalPinToPCMSK(PIN_ECHO) |= bit(digitalPinToPCMSKbit(PIN_ECHO));
  PCIFR |= bit(digitalPinToPCICRbit(PIN_ECHO));
  PCICR |= bit(digitalPinToPCICRbit(PIN_ECHO));

  sonar_servo.attach(PIN_SERVO, 500, 2400);  // ELEGOO's SG90 pulse range

  Serial.begin(115200);
  scout_fw::Features features;
  features.analog_ir = SCOUT_ANALOG_IR;
#if defined(PIN_VBAT)
  features.has_vbat = true;
#else
  features.has_vbat = false;
#endif
  features.has_button = SCOUT_HAS_BUTTON;
#if defined(PIN_IR_CL) && defined(PIN_IR_CR)
  features.corner_ir = true;
#else
  features.corner_ir = false;
#endif
  core.begin(SCOUT_PROFILE, features, millis());
}

void loop() {
  while (Serial.available() > 0) {
    core.feed((char)Serial.read());
  }

  scout_fw::Inputs in;
  in.now_ms = millis();
  readIr(in.ir_raw);
  in.sonar_echo_us = takeEcho();
  in.vbat_mv = readVbatMv();
  in.button_pressed = readButton();

  scout_fw::Outputs out;
  core.step(in, out);

  applyMotors(out.pwm_left, out.pwm_right, core.config().motor_flags);
  if (out.servo_deg != last_servo) {
    sonar_servo.write(out.servo_deg);
    last_servo = out.servo_deg;
  }
  if (out.trigger_ping) {
    triggerPing();
  }
#if defined(PIN_LED)
  digitalWrite(PIN_LED, out.led ? HIGH : LOW);
#endif

  // Never block on the serial port: send only what fits in its buffer.
  char buf[32];
  int room = Serial.availableForWrite();
  while (room > 0 && core.txAvailable() > 0) {
    const uint16_t n = core.readTx(buf, room < (int)sizeof(buf) ? (uint16_t)room : sizeof(buf));
    Serial.write((const uint8_t *)buf, n);
    room -= n;
  }
}
