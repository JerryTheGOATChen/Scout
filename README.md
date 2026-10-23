# Scout: an ELEGOO kit car that maps what its lidar can't see

**Autonomous frontier exploration on a $60 robot-car kit, with a Raspberry Pi 5 and an RPLIDAR C1, that also remembers the hazards a 2D lidar is blind to: stairs going down, glass, things below the scan plane, and tape lines you put on the floor.**

A 2D lidar sees a horizontal slice of the world 17 cm above the floor. It looks
straight over a stairwell (open floor, as far as it knows), straight through a
glass door, and over a shoe. Scout uses the cheap sensors that came in the kit
to cover those gaps, and keeps what they find:

- **Drop-offs and tape lines:** the kit's IR line sensors, pointed at the floor. The Uno stops the wheels within ~5 ms; the Pi records the edge as a permanent no-go line in the map.
- **Glass and low obstacles:** the kit's ultrasonic sensor sweeps on its servo; every echo is checked against the lidar over the whole sonar cone, and where the sonar repeatedly hits something the lidar sees through, that becomes a hazard.
- **It docks on a strip of tape** at the end and measures its own SLAM drift against that physical mark.

Everything is ROS 2 Jazzy, and every node in this repo is C++17 (the launch
files are Python, which is how ROS 2 launch files are written). The Uno runs a
small reflex firmware; the Pi 5 runs custom laser odometry (the motors have no
encoders), slam_toolbox, Nav2 with a custom costmap layer for the hazards, and
a frontier explorer.

## Results (simulation)

These come from the simulator in this repo, which runs the real software stack
(down to the firmware logic) against simulated motors, lidar, sonar and line
sensors, scored against ground truth by `scout_sim evaluate`.
See [the simulator section](#the-simulator) for what is and isn't simulated.

<p align="center">
  <img src="docs/img/apartment_world.png" width="430" alt="The simulated apartment: walls, furniture, a glass wall, two low boxes, two stair openings, a taped-off doorway">
  <img src="docs/img/apartment_mission_map.png" width="430" alt="What the robot mapped: SLAM map, its path, the hazards it found">
  <br><sub><b>Left:</b> the true apartment (gray furniture, <b>cyan glass</b>, <b>blue boxes below the lidar</b>, <b>red stair openings</b>, black tape across the office door). <b>Right:</b> what Scout came back with: the lidar map with its path (green), the drop-off and tape lines its IR sensors found (magenta) and the low boxes its sonar found (blue). The lidar map shows no wall between the living room and kitchen: that wall is glass.</sub>
</p>

| World | Line sensors | Coverage | Localization (mean / worst) | Hazards found | False alarms | Collisions | Fell | Docked (true end vs start) |
|---|---|---|---|---|---|---|---|---|
| Studio, 6 × 4.5 m | the kit's 3 | | | | | 0 | **yes** (2 runs of 2) | |
| Studio | + 2 corner modules | 100% | 1.3 / 4.5 cm | stair hole (79 cells), glass (21) | 0 | 0 | no | 1.3 cm, 0.9° |
| Apartment, 10 × 7 m | + 2 corner modules | 99.7% | 2.4 / 6.5 cm | stairwell (36), taped doorway (83), both low boxes (37) | 0 | 0 | no | 1.3 cm, 0.3° |

All with the current code and **no IMU**, like the real car (the first row is from an
earlier version; the geometry that made it fall hasn't changed).

The first row is the most useful result here: **the kit's own line sensors are
not enough**. They sit in a 3.6 cm row while the wheels are 12.5 cm apart, so
an edge met at more than ~36° off straight-on reaches a wheel first; the
simulated car drove off the studio's stair hole that way, twice. Two $1 IR
modules at the front corners, mounted a little outboard of the wheels, stopped
it in every run since (one earlier run with the modules exactly in line
with the wheels still fell; docs/HARDWARE.md has the geometry).

Hazards are only found where the robot goes: in the apartment it never had a
reason to approach the glass (the lidar sees the kitchen straight through it)
or the stair opening along the hallway, so those stay unknown, and the map
shows a doorway where the glass is. Each run here is one run, not an average.

**Odometry without encoders or an IMU** (`ros2 run scout_sim odom_check`, a 1 m
square and a 360° spin with deliberately mismatched motors and no gyro): the
lidar odometry ends within **0.2-1.6 cm and < 1°** (three runs).

**None of this has run on the real car yet.** The simulator is honest about
what it models (below), and the bring-up guide is written to find the
differences one layer at a time.

## How it works

```
 ┌──────────────────────── Raspberry Pi 5 (ROS 2 Jazzy) ────────────────────────┐
 │ RPLIDAR C1 ─► laser odometry (ICP, PWM-seeded) ─► odom ─► slam_toolbox         │
 │ hazard mapper ◄─ line-sensor drops, sonar vs lidar ─► HazardLayer ─► Nav2      │
 │ frontier explorer ─► Nav2 ─► twist_mux ─► collision monitor ─► base_bridge     │
 │ mission: undock ─► explore ─► return ─► dock on the tape ─► save               │
 └──────────────────────────────────────────────┬───────────────────────────────┘
                                   USB serial (text protocol, checksummed)
 ┌──────────────────────────────────────────────┴───────────────────────────────┐
 │ ELEGOO UNO R3: drop-off reflex, watchdog, PWM ramp, sonar sweep + echo timing  │
 └────────────────────────────────────────────────────────────────────────────────┘
```

- **The Uno does reflexes, the Pi does control.** The Uno owns what must be fast or
  outlive the Pi (the drop-off stop, the watchdog). Velocity control runs on the Pi,
  because the sensor that measures motion (the lidar) is there: a calibrated
  motor model plus a heading trim. The car has no wheel encoders and no IMU.
- **Odometry from the lidar:** point-to-line ICP against keyframes, deskewed and
  seeded by the PWM the Uno actually applies, with degeneracy handling for
  featureless corridors. (An IMU is optional: with one, an EKF adds the gyro.)
- **Hazards in their own costmap layer**, so the lidar can't "clear" a stairwell
  it looks straight over. The frontier search runs on that costmap, so a frontier
  behind a drop-off line is unreachable by construction.

The full design, with the numbers and what broke along the way, is in
[docs/DESIGN.md](docs/DESIGN.md).

## Repository

| Package | What's in it |
|---|---|
| [`firmware/`](firmware) (`scout_firmware`) | Uno firmware (Arduino/PlatformIO) for ELEGOO V2/V3/V3 Plus (L298N) and V4 (TB6612); its logic also builds as a library for the simulator and unit tests |
| `scout_base` | `base_bridge` (serial ↔ ROS, motor model, heading trim), `motor_calibration`, `scout_hw` bring-up tool, optional `imu_node` (MPU-6050/6500/9250, ICM-20948) |
| `scout_odometry` | laser odometry |
| `scout_hazards` | hazard mapper + `HazardLayer` Nav2 costmap plugin |
| `scout_explore` | frontier explorer |
| `scout_mission` | mission manager (undock, explore, return, dock, save), safety supervisor, Nav2 starter |
| `scout_sim` | the simulator, test worlds, `evaluate` and `odom_check` |
| `scout_description` | URDF; every dimension in `config/geometry.yaml` |
| `scout_bringup` | launch files and all configuration |
| `scout_interfaces` | messages |

Docs: [HARDWARE](docs/HARDWARE.md) (parts, wiring, mounting, what the line
sensors can't catch) · [BRINGUP](docs/BRINGUP.md) (ten phases from parts to a
mission) · [DESIGN](docs/DESIGN.md) · [PROTOCOL](docs/PROTOCOL.md) (Pi ↔ Uno).

## Try it

### In simulation (any Ubuntu 24.04 + ROS 2 Jazzy machine)

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization ros-jazzy-twist-mux ros-jazzy-foxglove-bridge libyaml-cpp-dev
cd ~/elegoo_scout && colcon build --symlink-install && source install/setup.bash

ros2 launch scout_bringup bringup.launch.py mode:=sim                       # small studio
ros2 launch scout_bringup bringup.launch.py mode:=sim world:=apartment      # 10 x 7 m apartment
ros2 launch scout_bringup bringup.launch.py mode:=sim corner_sensors:=true  # with the corner drop sensors
ros2 launch scout_bringup bringup.launch.py mode:=sim rviz:=true            # watch in RViz
```
Watch in Foxglove (`ws://localhost:8765`, import `scout_bringup/foxglove/scout_layout.json`) or RViz: `/map`, `/hazards/markers`,
`/explore/frontiers`, and `/sim/world` (the true world, glass and holes included).
Results land in `~/scout_maps/<date_time>/`. Score a run:
```bash
ros2 run scout_sim evaluate --ros-args -p use_sim_time:=true \
  -p world_file:=$PWD/scout_sim/worlds/studio.yaml -p out:=result.yaml
```

### On the robot

Follow [docs/BRINGUP.md](docs/BRINGUP.md): flash the Uno, set up the Pi with
`scripts/setup_pi.sh`, then calibrate (wheels, line sensors, motor model) before
the first mission:
```bash
ros2 launch scout_bringup bringup.launch.py
```

### Tests

```bash
colcon test && colcon test-result --verbose
```
Firmware logic (16), laser odometry (6) and its motion prior (3), frontier
search (4), hazard map (4), protocol, motor model and heading trim (15), safety
classifier and PNG writer (6), simulator world (5): 59 in all.

## The simulator

`scout_sim` sits at the serial port: `base_bridge` talks the real protocol to
the real firmware logic, and only the physical world is simulated: motors
(with per-side deadbands and gains different from what the software assumes,
skid on turns, lag), the RPLIDAR C1 (720 beams with intensities, newest-first, motion during
the sweep, noise, dropouts), the HC-SR04 on its servo (beam width, no echo off
grazing surfaces), the line sensors (digital V3 or analog V4), and an IMU only
with `imu:=true` (the stock car has none). The
worlds are 2D: walls, furniture, glass, low boxes, holes, tape. It runs on its
own clock (`/clock`), so nothing depends on the host's wall clock. It doesn't
model wheel slip on carpet, lidar reflections off mirrors or black surfaces,
sonar crosstalk, or anything 3D.
