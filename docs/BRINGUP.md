# Bring-up: from parts to an autonomous mission

Ten phases, each with a check that has to pass before the next. Don't skip
ahead: when a full mission misbehaves, it's almost always something one of
these checks would have caught in a minute.

Conventions: **Pi$** runs on the Raspberry Pi (over SSH), **PC$** on your
computer. Every terminal on the Pi needs `source ~/elegoo_scout/install/setup.bash`.

---

## Phase 0: the Pi

1. Flash **Ubuntu Server 24.04 LTS (64-bit)** with Raspberry Pi Imager; in its
   settings, set the hostname (`scout`), your Wi-Fi, a user and enable SSH.
   (Ubuntu, not Raspberry Pi OS: ROS 2 Jazzy has binary packages for Ubuntu 24.04 arm64.
   Imager lists newer Ubuntu releases first: it must say **24.04**.)
   Ubuntu Server doesn't announce `scout.local`: find the Pi's IP on your
   router (or scan for MAC prefix `2c:cf:67`), log in, and
   `sudo apt install avahi-daemon`.
2. Install ROS 2 Jazzy (ros-base is enough) following docs.ros.org, "Ubuntu (deb packages)".
   If `apt` complains that `libzstd-dev` or `liblz4-dev` "Depends ... but ... is to be
   installed", the image is missing the `noble-updates` source: add it to the
   `Suites:` line in `/etc/apt/sources.list.d/ubuntu.sources`
   (`Suites: noble noble-updates noble-backports`), then `sudo apt update`.
3. Copy the code over from your PC (source only; the Pi builds its own),
   then set up. With a private GitHub repo, push straight to the Pi over SSH:
   ```bash
   Pi$ git init -b main ~/elegoo_scout && git -C ~/elegoo_scout config receive.denyCurrentBranch updateInstead
   PC$ git remote add pi jerry@scout.local:elegoo_scout && git push pi main
   Pi$ cd ~/elegoo_scout && ./scripts/setup_pi.sh
   ```
   (`git push pi main` again whenever you change code on the PC. With a public
   repo, `git clone` on the Pi works too.)
   It installs Nav2, slam_toolbox, robot_localization, twist_mux, Foxglove
   bridge and the build tools; gives you serial-port access; installs the
   udev rules; fetches the RPLIDAR driver with C1 support
   (the apt one is too old); adds swap on 2 and 4 GB Pis; and builds
   (15-25 min, about twice that on a 2 GB Pi). Log out and back in, then reboot.

**Check:** `ros2 pkg list | grep scout` lists 10 packages.

Viewing: install **Foxglove** on your PC and open a connection to
`ws://scout.local:8765` (or the Pi's IP). Everything below shows up there.
Import the ready-made layout once (Layouts → Import from file →
`scout_bringup/foxglove/scout_layout.json`): the map view follows the robot,
and a second view shows just the lidar from the robot's point of view
(forward is up), coloured by return strength. On
WSL, Foxglove on Windows is the easy path; ROS 2 discovery between WSL and a
Pi over Wi-Fi is painful.

Power check: in a second terminal, `./scripts/power_log.sh power.csv` logs the
supply voltage, the Pi's own power (USB devices come on top), CPU load and
throttling once a second. The simulator (`bringup.launch.py mode:=sim`) runs
the full SLAM + Nav2 + mission stack without the car, so it's a good worst-case
load test. **Check:** `in_v` stays above 4.75 V and `throttled` stays `0x0`.

## Phase 1: firmware and wheels

1. Unplug the kit's Bluetooth module. Flash the firmware (firmware/README.md),
   with `SCOUT_PROFILE` matching your kit (docs/HARDWARE.md).
2. Plug the Uno into the Pi. **Check:** `ls -l /dev/elegoo` exists. If not,
   `lsusb` shows the chip; add its IDs to `scripts/99-scout.rules`.
3. Live view:
   ```bash
   Pi$ ros2 run scout_base scout_hw monitor
   ```
   **Check:** the line sensors change when you slide paper/tape under them,
   and the sonar ranges change when you move your hand in front.
4. Wheels: put the car on a box, wheels free.
   ```bash
   Pi$ ros2 run scout_base scout_hw wheels
   ```
   It spins each side and asks what you saw, then prints `motor_flags: N`.
   Put N into `scout_bringup/config/hardware.yaml` (`base_bridge: motor_flags`).
5. Sonar servo: `scout_hw send "S,0,0,15"` holds the sonar at "straight
   ahead". If it isn't, change `servo_center` (e.g. 85 or 95) until it is; if
   `scout_hw sonar` shows +45° pointing to the robot's right, set `servo_sign: -1`.

## Phase 2: line sensors

```bash
Pi$ ros2 run scout_base scout_hw ir
```
It samples the floor, your tape (answer `n` if you won't use tape: then only
drop-off detection is calibrated, which is all the robot needs), and the car
held 5 cm up, and prints the settings: `ir_dark_level` for V2/V3 kits, `ir_line_threshold` /
`ir_void_threshold` for V4. Put them in `hardware.yaml`.

**Check (reflex):** with the car on the box, open a serial monitor at 115200
(or `screen /dev/elegoo 115200`) and type `!M,120,120` repeatedly (the
watchdog stops the wheels 0.3 s after the last one) while you slide a sheet of
black paper under the line sensors: the wheels must stop for forward. `!M,-120,-120`
(reverse) must still turn them. Phase 4 repeats this on the floor.

If your floor reads "dark" everywhere, the IR sensors can't work on it: drop-off
and tape detection won't either. Test on a lighter floor, or set
`ir_reflex: false` and know that the robot is then blind to stairs.

## Phase 3: lidar and robot model

```bash
Pi$ ros2 launch scout_bringup robot.launch.py
```
1. **Lidar direction:** in Foxglove's lidar view (fixed frame `base_footprint`,
   forward is up), put a box 50 cm in front of the robot.
   **Check:** it appears in front (+x, red axis). If it shows up behind, set
   `lidar: yaw: 3.14159` in `scout_description/config/geometry.yaml`. If it's
   mirrored left/right, set `inverted: true` under `rplidar_node` in hardware.yaml.
2. **Sonar frame:** show `/sonar/range`. **Check:** the cone sweeps across the
   front and points where the sensor points.
3. **Odometry while still:** `ros2 topic echo /odometry/filtered --field pose.pose.position`
   stays within a millimeter or two while the robot sits still.
4. **Odometry by hand:** slowly turn the car a quarter turn left on the floor.
   **Check:** the robot model in Foxglove (fixed frame `odom`) turns left by
   about 90°. The car has no IMU; this is the lidar odometry at work.

## Phase 4: drive it, test the reflexes

With `robot.launch.py` still running:
```bash
Pi$ ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
(It publishes `/cmd_vel`, which base_bridge listens to directly here; in the
full stack use `--ros-args -r cmd_vel:=cmd_vel_teleop`.) Lower the speed to
~0.15 m/s with `z`.

**Checks:**
- Forward goes forward, `j`/`l` turn left/right in place.
- Driving straight, it curves a little at first and less after a few seconds
  (the heading trim learns the left/right mismatch). If it curves badly,
  phase 5 will fix the model.
- **Watchdog:** stop teleop with Ctrl-C mid-drive: the car stops within 0.3 s.
- **Drop-off reflex, safely:** on the floor, lay a sheet of black paper (V2/V3:
  reads exactly like a drop-off) and drive slowly at it. It must stop with the
  sensors at the paper's edge and refuse to go forward until you reverse. Then
  try the real thing at a table edge **with your hand under the edge**.
- **Lift:** pick the car up while driving: wheels stop.

## Phase 5: motor calibration

Clear 1.5 m in front of and behind the car, with walls in view of the lidar.
```bash
Pi$ ros2 launch scout_bringup robot.launch.py      # terminal 1
Pi$ ros2 run scout_base motor_calibration           # terminal 2
```
It drives back and forth and spins at five PWM levels, measures the motion
with the lidar odometry, and writes `~/scout_motor_model.yaml`:
per-side deadband and gain, effective track width, turn boost. Copy them into
hardware.yaml.

## Phase 6: odometry against a tape measure

Mark the floor, teleop the robot 2 m straight and back, then a full turn in place.
**Check:** `/odom_laser` and `/odometry/filtered` agree with the tape measure
to a few cm and a few degrees. (In simulation, `ros2 run scout_sim odom_check`
does this automatically: about 3 cm and 1-4° over a 1 m square and a full spin.)

Bad here usually means: lidar not centered or its height wrong in
geometry.yaml, a wobbly lidar mount, or the scan direction (phase 3).

## Phase 7: map by hand

```bash
Pi$ ros2 launch scout_bringup bringup.launch.py mission:=false
Pi$ ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_teleop
```
Drive slowly around a couple of rooms, including a loop.
**Check:** the map in Foxglove (`/map`) has straight walls, and closing the
loop doesn't leave a doubled wall. Save it:
```bash
Pi$ ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '/home/ubuntu/test_map'}}"
```

## Phase 8: Nav2

Same launch. In Foxglove, publish a pose on `/goal_pose` (the 3D panel's
"publish pose" tool) a few meters away. **Check:** it plans around furniture,
drives there at ~0.18 m/s, doesn't clip door frames, and stops within 20 cm.
Throw a shoe (too low for the lidar) in its path: the sonar should make it slow
and stop (collision monitor), then go around once the hazard mapper marks it.

## Phase 9: the mission

1. *Optional:* lay the **dock strip**: 50-60 cm of 48 mm black tape. Place the car so its
   line sensors sit on the front end of the strip and the strip runs straight
   back under the car. Without it, the robot starts wherever you put it, comes
   back to that spot using the map alone, and skips the docking and drift measurement.
2. Clear stairs you don't want tested, or **stand by them**: the drop-off
   reflex works for straight-on approaches; see "What the line sensors can't
   catch" in docs/HARDWARE.md. The optional corner sensors close most of that gap.
3. Optional no-go line: tape across a doorway.
4. Go:
   ```bash
   Pi$ ros2 launch scout_bringup bringup.launch.py
   ```
   It rolls off the strip (if there is one), explores until no reachable frontier is left (or 20
   min), drives back, follows the strip onto the dock (if there is one), and saves everything to
   `~/scout_maps/<date_time>/`: `map.pgm/.yaml`, the slam_toolbox pose graph,
   `hazards.yaml`, `mission_map.png` and `mission_report.yaml` (including how
   far SLAM drifted, measured against the dock).

Watch `/mission/status`. Pause any time: `ros2 topic pub --once /pause std_msgs/msg/Bool "{data: true}"`
(and `false` to resume). Stop: Ctrl-C (the Uno's watchdog stops the wheels).

---

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `lost the Uno: no hello` | Bluetooth module still plugged in; wrong `port`; firmware not flashed |
| Robot never moves; `base/state` flags show `FWD_BLOCKED` | line sensors see "dark": wrong `ir_dark_level`, dark floor, or it's on the dock strip (the mission handles that) |
| Moves in `scout_hw` but not with ROS | something else holds the serial port; or `cmd_vel` isn't reaching base_bridge: `ros2 topic echo /cmd_vel` |
| One side doesn't turn | `motor_flags` (phase 1) |
| Only one wheel of a pair turns, the other hums or twitches; the board sometimes resets | the battery or motor wiring can't deliver the start-up current: re-seat the cells (stretched holder springs are common), tighten the L298N motor terminals (two wires share each screw), check the battery plug |
| Map smeared or doubled | lidar mount wobbles; lidar not centered; `lidar: yaw` wrong; driving too fast while turning |
| Nav2 "Failed to make progress" | motor model too weak (phase 5), or deadband too low: the wheels get PWM but don't turn |
| Phantom obstacles in front | sonar pointing at the floor (tilt it up a few degrees) or `servo_center` off |
| `/dev/rplidar` missing | the Uno and lidar adapter use the same USB chip: match on `KERNELS` (USB port path) in the udev rule instead of IDs |
| Pi reboots when motors start | Pi powered from the motor battery: use the power bank |
| The USB link to the UNO drops (`no hello`, device re-appears) as soon as the sonar starts sweeping | the car's batteries are off, so the servo runs off the USB port and browns out the board: switch the batteries on |
| The UNO answers once, then `no reply from the Uno` on every later run | its Holtek HT42B534 USB chip stops sending after the port is reopened. The serial code resets it over USB before each open, which needs the `usb` line in `scripts/99-scout.rules` installed (`setup_pi.sh` does it). By hand: unplug and replug the UNO |
