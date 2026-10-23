// Pin maps for the ELEGOO Smart Robot Car kits, taken from ELEGOO's own
// tutorial code (V3.0 2019.10.12, V3.0 Plus 2021.01.29, V4.0 2023.02.01).
//
// Pick your kit here, or pass -DSCOUT_PROFILE=... (platformio.ini does).
//   3 = V2.0 / V3.0 / V3.0 Plus: L298N driver board, digital line sensors
//   4 = V4.0: TB6612 shield, analog line sensors, battery divider, button
#ifndef SCOUT_PROFILES_H_
#define SCOUT_PROFILES_H_

#ifndef SCOUT_PROFILE
#define SCOUT_PROFILE 3
#endif

#if SCOUT_PROFILE == 3
// ---- V2.0 / V3.0 / V3.0 Plus -------------------------------------------
#define SCOUT_DRIVER_L298N 1
// L298N channel 1 (IN1/IN2) and channel 2 (IN3/IN4). ELEGOO's sketches drive
// forward with IN1=H IN2=L and IN3=L IN4=H, and turn left by reversing
// channel 1, so channel 1 is the left side. Their V3.0 and V3.0 Plus code
// disagree on which enable pin is which (5 vs 6); they always write the same
// speed to both, so it never mattered to them. If only one side responds in
// the wheel test, set motor flag MF_SWAP_PWM (see docs/BRINGUP.md).
#define PIN_CH1_EN 5
#define PIN_CH1_A 7  // IN1
#define PIN_CH1_B 8  // IN2
#define CH1_FWD_A HIGH
#define PIN_CH2_EN 6
#define PIN_CH2_A 9   // IN3
#define PIN_CH2_B 11  // IN4
#define CH2_FWD_A LOW

#define SCOUT_ANALOG_IR 0
#define PIN_IR_L 2
#define PIN_IR_M 4
#define PIN_IR_R 10

#define PIN_SERVO 3
#define PIN_TRIG A5
#define PIN_ECHO A4
#define ECHO_PCINT_VECT PCINT1_vect  // A4 = PC4, pin-change group 1

#define PIN_LED 13
// Optional corner drop-off sensors (two TCRT5000 modules, D0 output), see
// docs/HARDWARE.md. Uncomment to enable:
// #define PIN_IR_CL A0
// #define PIN_IR_CR A1
// No battery sense on these kits. To add one, wire a divider from the
// battery to a free analog pin (A0..A3) and define these, e.g. 10k + 4.7k:
//   #define PIN_VBAT A0
//   #define VBAT_MV_PER_COUNT_X100 1552   // 5000 mV / 1024 * (10 + 4.7) / 4.7 * 100
#define SCOUT_HAS_BUTTON 0

#elif SCOUT_PROFILE == 4
// ---- V4.0 --------------------------------------------------------------
#define SCOUT_DRIVER_TB6612 1
// TB6612 with one direction pin per channel (the second input is inverted on
// the board). A = right side, B = left side; HIGH = forward.
#define PIN_MOTOR_STBY 3
#define PIN_RIGHT_PWM 5  // PWMA
#define PIN_RIGHT_DIR 7  // AIN1
#define PIN_LEFT_PWM 6   // PWMB
#define PIN_LEFT_DIR 8   // BIN1

#define SCOUT_ANALOG_IR 1
#define PIN_IR_L A2
#define PIN_IR_M A1
#define PIN_IR_R A0

#define PIN_SERVO 10
#define PIN_TRIG 13
#define PIN_ECHO 12
#define ECHO_PCINT_VECT PCINT0_vect  // D12 = PB4, pin-change group 0

// pin 13 is the trigger, so there is no free LED pin
// Optional corner drop-off sensors on the IR-receiver and spare servo pins:
// #define PIN_IR_CL 9
// #define PIN_IR_CR 11
#define PIN_VBAT A3
// ELEGOO: V = raw * 5 / 1024 * (10 + 1.5) / 1.5, then +8% empirical correction
#define VBAT_MV_PER_COUNT_X100 4043
#define SCOUT_HAS_BUTTON 1
#define PIN_BUTTON 2

#else
#error "SCOUT_PROFILE must be 3 (V2/V3/V3 Plus) or 4 (V4)"
#endif

#endif  // SCOUT_PROFILES_H_
