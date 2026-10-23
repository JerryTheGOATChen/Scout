# Hardware

What goes where on the ELEGOO car, and why. Measure your build afterwards and
put the numbers in [`scout_description/config/geometry.yaml`](../scout_description/config/geometry.yaml):
the URDF, the Nav2 footprint and the simulator all read that one file.

## Parts

| Part | Notes |
|---|---|
| ELEGOO Smart Robot Car kit (V2.0 / V3.0 / V3.0 Plus, or V4.0) | UNO R3, motor driver, 4 TT gear motors (1:48, **no encoders**), 3 IR line sensors, HC-SR04 ultrasonic on an SG90 servo, 2S Li-ion pack. No IMU on V2/V3 |
| Raspberry Pi 5 (4 or 8 GB) | + active cooler (it throttles without one) + 32 GB+ microSD |
| SLAMTEC RPLIDAR C1 | 360°, 10 Hz, 12 m, USB adapter included |
| USB-C power bank for the Pi | PD, 5 V 3 A minimum (5 A is better), ~10 000 mAh |
| Top plate + standoffs | 3 mm acrylic, plywood or 3D-printed; M3 standoffs 40-60 mm |
| *Optional:* 2 × TCRT5000 IR modules | corner drop-off sensors, ~$1 each (see below) |
| *Optional:* black tape, 48 mm | the dock strip, and no-go lines |
| *Optional:* IMU breakout on I2C | not needed. MPU-6050 (GY-521), MPU-6500/9250 or ICM-20948 on the Pi's header, then `imu:=true` (see the end of this page) |

## What the kit gives you, and what it doesn't

- **Motors: plain DC gear motors, no encoders.** The four yellow TT motors are
  brushed DC motors in a 1:48 gearbox. They feel a bit like servos because the
  gearbox resists turning by hand, but they have no position or speed feedback:
  each one has exactly **two wires**. (An encoder motor has four to six wires
  and a slotted disc or magnet ring on the shaft.) The only servo in the kit is
  the small blue SG90 that turns the ultrasonic sensor.
- **No IMU** on V2.0/V3.0/V3.0 Plus. (The V4.0 shield has an MPU-6050, but it
  sits on the Uno's bus and this project doesn't use it.)
- **What measures motion, then:** the lidar. Scan matching gives position and
  turn rate (`scout_odometry`), and the PWM the Uno reports applying predicts
  changes between scans. In simulation, with no gyro, this ends a 1 m square
  and a full spin within 2 cm and 1°.
- **What the kit's own sensors are used for:** the 3 IR line sensors find
  drop-offs and tape lines (the Uno stops in ~5 ms; the Pi maps them) and follow
  the dock strip; the ultrasonic, swept on its servo, finds glass and low
  obstacles the lidar can't see, and feeds Nav2's collision monitor.

## Which kit do you have?

The firmware supports both families; pick yours in
[`firmware/scout_uno/src/profiles.h`](../firmware/scout_uno/src/profiles.h).

| You see | Kit | `SCOUT_PROFILE` |
|---|---|---|
| A separate red **L298N** board with a black heatsink; line sensors wired to pins **2, 4, 10**; sonar on **A4/A5**; servo on pin **3** | V2.0 / V3.0 / V3.0 Plus | `3` (default) |
| One shield on the Uno labeled SmartCar-Shield (TB6612 driver), a mode button and an RGB LED on it; line sensors on **A0-A2** | V4.0 | `4` |

The pin maps come from ELEGOO's own tutorial code for each kit. On V3 kits the
two motor-speed pins are labeled differently in different ELEGOO sketches, so
which one drives which side depends on your wiring harness; `scout_hw wheels`
finds out and gives you the setting.

## Power: two separate supplies

```
 2S Li-ion pack (7.4 V) ──► kit's switch ──► motor driver + Uno (+ servo, sonar, line sensors)
 USB-C power bank (5 V) ──► Raspberry Pi 5 ──► USB: RPLIDAR C1, Uno (data)
```

- **Keep the Pi off the motor battery.** Four TT motors stalling at once pull
  the 2S pack down hard; a Pi on the same supply browns out and reboots
  mid-mission. A power bank isolates it. (If you must share the pack, use a
  5 V / 5 A buck converter and a separate cell group.)
- The USB cable between the Pi and the Uno also joins their grounds, which the
  serial link needs. Nothing else to wire.
- With a 3 A supply, the Pi 5 limits its USB ports to 600 mA total. The lidar
  needs about 230 mA, so it's fine, but `setup_pi.sh` adds
  `usb_max_current_enable=1` to `/boot/firmware/config.txt` for headroom.
- **Unplug the kit's Bluetooth module.** It sits on the Uno's serial pins
  (0/1) and fights the USB link to the Pi. (V4: set the shield's switch to
  "upload"/away from the camera.)

## Optional: an IMU (Pi 5 header)

Not needed: the stock car runs without one. A gyro does make turns a little
easier for the odometry and lets the heading loop react faster. If you add one:

| IMU pin | Pi 5 pin |
|---|---|
| VCC | pin 1 (3.3 V) |
| GND | pin 6 |
| SDA | pin 3 (GPIO2) |
| SCL | pin 5 (GPIO3) |

Enable I2C (`dtparam=i2c_arm=on,i2c_arm_baudrate=400000` in
`/boot/firmware/config.txt`, add yourself to the `i2c` group if it exists,
reboot). Check it with `i2cdetect -y 1`: the IMU shows up at `68` (or `69` if
its AD0 pin is high). Then launch with `imu:=true`: `imu_node` finds the chip,
and an EKF fuses the gyro with the lidar odometry.

Mount it **rigidly** (double-sided foam tape is fine; a dangling breakout
vibrates), as close to the middle of the car as you can, flat, with its X arrow
pointing forward if you can. If it's rotated, enter the rotation in
`geometry.yaml` → `imu: roll/pitch/yaw`; nothing else changes.

## Mounting the lidar

```
   side view                         top view
          ┌────┐  RPLIDAR C1            ┌──────────────┐
   ───────┴────┴─────── top plate       │    ┌────┐    │
     │   Pi 5 (under the plate)   │     │    │ C1 │    │  ← centered over the
     │                            │     │    └────┘    │    middle of the wheels
   ══╪════════════════════════════╪══   │  Pi 5 below  │
     ║ sonar on servo   Uno+driver║     │sonar ▶       │
   ══╪════════════════════════════╪══   └──────────────┘
    (o)                          (o)
```

- Put it on a new top plate, **above everything else** on the car: the scan
  plane must clear the servo, the sonar and your fingers on the switch. 40-60 mm
  standoffs on the kit's top deck usually do it.
- **Centered** over the midpoint between the axles. A skid-steer car turns
  about that point; an off-center lidar sweeps sideways in every turn, which
  makes scan matching harder.
- The C1 sees nothing closer than ~5 cm; the software ignores returns under
  15 cm so cables and standoffs on the plate don't matter.
- **Measure the height of its scan plane** above the floor (about 25 mm above
  the C1's base) and put it in `geometry.yaml` → `lidar: z`. Anything lower
  than that height is invisible to it, which is exactly what the sonar is for.
- Cable toward the back. Whether the scan needs a 180° turn depends on the
  driver; bring-up phase 3 has a 30-second check.

The Pi goes under the plate (or on the kit's top deck at the back), the power
bank on the lowest deck or under the Pi, as low as possible: the car is
top-heavy with all this.

## The line sensors: what they can and can't catch

The kit's three line sensors sit in a row 1.8 cm apart under the front edge,
about 4 cm ahead of the front axle. The Uno stops forward motion within ~5 ms
of any of them losing the floor. That protects the car when it drives **at** a
drop-off. It does not when it approaches one at a steep angle:

```
            drop-off edge
   ─────────────────────────────────────
              ╲   ← approaching at > 42° from straight-on:
     [L M R]   ╲     the front wheel crosses the edge before any sensor does
   (o)       (o)
```

Sensors are at x = 10 cm, |y| ≤ 1.8 cm; front wheels at x = 6 cm, y = ±6.25 cm.
A wheel leads the outermost sensor when tan(angle) > (10 − 6) / (6.25 − 1.8),
i.e. beyond about 42° off perpendicular. The car also needs ~6 mm to stop
(4 ms debounce plus braking from 0.18 m/s), so the sensor must lead the wheel
by at least that much, which brings the safe limit down to about **36°**. The
simulator found this the hard way: approaching a stairwell hole at 41°, the
right sensor reached the edge 1 mm before the front-right wheel, and the
wheel went over. Approaches closer to straight-on are safe.

**The fix costs $2:** two TCRT5000 IR modules at the front corners, ahead of
the front wheels **and slightly outboard of them** (x ≈ 10 cm, y ≈ ±7.5 cm, in
line with the wheels' outer faces). Outboard matters: the simulator's second
fall came with corner sensors mounted exactly in line with the wheels (±6.2 cm),
while the car drove almost parallel to an edge and drifted toward it; sensor
and wheel reached the edge together. A strip of plywood or a 3D-printed bar
across the front, as wide as the wheels, holds them. Wire them to the free pins:

| | V2/V3 (profile 3) | V4 (profile 4) |
|---|---|---|
| corner left module D0 | A0 | D9 (IR receiver pin, unused) |
| corner right module D0 | A1 | D11 (second servo pin, unused) |
| VCC / GND | 5 V / GND on the sensor shield | 5 V / GND |

Then uncomment `PIN_IR_CL` / `PIN_IR_CR` in `profiles.h` and reflash. The
firmware treats them like the others (any one stops the car), the Pi learns
they exist from the firmware's hello message, and the hazard mapper uses their
positions from `geometry.yaml` → `corner_sensors`. Turn each module's
potentiometer until its LED is on over your floor and off when you hold it
5 cm in the air. In simulation (`corner_sensors:=true`) you can compare the two
setups; see the README.

## The floor

- The line sensors need a floor that reflects IR: wood, tile, light carpet.
  On black or very dark floors they read "dark" everywhere; run `scout_hw ir`
  first and see docs/BRINGUP.md if that happens.
- V2/V3 sensors are digital: they can't tell black tape from a drop-off, so
  both are treated as no-go. The V4's analog sensors can, so tape and drop-offs
  are recorded separately.
- **No-go lines:** a strip of black tape on the floor becomes a wall the
  robot remembers (useful across a doorway you want it to stay out of).
- **Dock strip:** a 50-60 cm strip of 48 mm black tape, laid so that the car
  starts with its line sensors on the strip's front end and the strip runs
  back under the car. The robot drives off it at the start and docks back
  onto it at the end, which is how it measures its own SLAM drift.
