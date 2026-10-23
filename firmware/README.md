# Scout firmware (Arduino UNO R3)

The Uno is the robot's reflex layer: motor PWM, the drop-off stop, the
watchdog and the sonar sweep. Everything it decides lives in
[`scout_uno/src/core/fw_core.cpp`](scout_uno/src/core/fw_core.cpp), plain C++
with no Arduino calls; [`scout_uno.ino`](scout_uno/scout_uno.ino) only reads
and writes pins. The same core is compiled for the PC (this folder is also the
ROS package `scout_firmware`) so the simulator and the unit tests run exactly
the logic that runs on the Uno.

## 1. Pick your kit

Edit `scout_uno/src/profiles.h`: `#define SCOUT_PROFILE 3` for V2.0/V3.0/V3.0
Plus (default), `4` for V4.0. Not sure? See docs/HARDWARE.md. If you fitted the
optional corner sensors, uncomment `PIN_IR_CL` / `PIN_IR_CR` there.

## 2. Flash it

**Unplug the Bluetooth module first** (it shares the serial pins).

Arduino IDE: open `scout_uno/scout_uno.ino`, board "Arduino Uno", port, Upload.
The Servo library ships with the IDE.

arduino-cli:
```bash
arduino-cli core install arduino:avr
arduino-cli lib install Servo
arduino-cli compile --fqbn arduino:avr:uno firmware/scout_uno
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno firmware/scout_uno
```

PlatformIO: `cd firmware/scout_uno && pio run -e v3 -t upload` (or `v4`, `v3_corners`).

It uses about 13 KB of flash (41%) and 1 KB of RAM (50%).

## 3. Check it

Open a serial monitor at 115200 baud: you should see `$H,1.0.0,1,3,0*..` and
then `$T,...` lines 50 times a second. Type `!Q` for the config. With the
wheels off the ground, `!M,120,120` spins them for 0.3 s (the watchdog stops
them when commands stop). Then run `scout_hw wheels` from the Pi
(docs/BRINGUP.md, phase 1). The protocol is in docs/PROTOCOL.md.

## Tests

```bash
colcon build --packages-select scout_firmware
colcon test --packages-select scout_firmware && colcon test-result --verbose
```
