# Design

How the robot is put together, why, and what broke along the way.

## Constraints that shaped it

| Constraint | Consequence |
|---|---|
| TT gear motors with **no encoders**, and **no IMU** (V2/V3) | Odometry comes from the lidar alone (scan matching). The motors are driven open-loop through a calibrated model; the applied PWM predicts motion between scans, and a slow trim on the lidar's turn rate corrects the left/right mismatch. An IMU is optional. |
| Uno: 16 MHz, 2 KB RAM, no ROS | It runs a small firmware with a text protocol, not micro-ROS. It does only what must be fast or must survive the Pi crashing. |
| V2/V3 line sensors are **digital** | Black tape and a drop-off read the same, so both are treated as no-go. (V4's analog sensors can tell them apart, and the code does when it can.) |
| Line sensors 3.6 cm wide, wheels 12.5 cm apart | Steep-angle approaches to a drop-off reach a wheel before a sensor. The geometry and the $2 fix are in docs/HARDWARE.md. |
| 2D lidar at 13 cm | Blind to drop-offs, glass and anything lower than 13 cm. That's the gap the line sensors and the sonar fill. |
| Raspberry Pi 5 | Enough for slam_toolbox + Nav2 (RPP controller, not MPPI) + the custom nodes, all in C++. |
| Developed on WSL2 | Its wall clock steps back by up to a second. The simulator runs on its own clock (`/clock`). |

## The split: what runs where

```
┌──────────────────────────── Raspberry Pi 5 (ROS 2 Jazzy) ─────────────────────────────┐
│                                                                                        │
│  rplidar_node ──/scan──┬──► laser_odometry ──/odom_laser──┐                            │
│  (imu_node, optional) ─┼──────────────────────────────────┴─► odom → base (laser odom,│
│                        │                                      or an EKF with a gyro)  │
│                        │                  /base/odom_cmd ─┘   (robot_localization)    │
│                        ├──► slam_toolbox ── map → odom, /map                          │
│                        ├──► Nav2 costmaps (obstacle + HAZARD layer)                   │
│                        └──► hazard_mapper ◄── /sonar/range, /safety/drop_events       │
│                                  │ /hazards/cloud                                     │
│  explorer ── frontiers on the global costmap ──► NavigateToPose ──► Nav2              │
│  mission_manager ── undock, explore, return, dock, save                               │
│  safety_supervisor ── classifies drops, backs off, holds when lifted                  │
│                                                                                        │
│  Nav2 ─► smoother ─┐                                                                   │
│  safety ───────────┼─► twist_mux ─► collision_monitor ─► /cmd_vel ─► base_bridge      │
│  teleop, docking ──┘                                    (motor model + yaw trim)      │
└──────────────────────────────────────────────▲──────────────────────────┬─────────────┘
                                 telemetry 50 Hz, sonar pings             │ wheel PWM
                                               │   USB serial, docs/PROTOCOL.md
┌──────────────────────────────────────────────┴──────────────────────────▼─────────────┐
│ ELEGOO UNO R3: drop-off reflex (~5 ms), watchdog, PWM ramp, sonar sweep + echo timing  │
│ L298N or TB6612 · 3 (+2) line sensors · HC-SR04 on SG90 servo · battery sense (V4)     │
└────────────────────────────────────────────────────────────────────────────────────────┘
```

**The Uno owns what must be fast or must outlive the Pi:**
- the drop-off reflex: positive wheel commands are zeroed within one loop
  (~1 ms) of a debounced (4 ms) dark reading; reversing is always allowed;
- the watchdog: no motor command for 300 ms means motors off;
- acceleration ramping (speeding up is limited, braking never is);
- the sonar sweep: servo settling and echo timing with a pin-change
  interrupt, so a ping never blocks the loop.

**The Pi owns velocity control,** because the only sensor that measures
motion (the lidar) is on the Pi. A velocity control loop on the Uno would
have nothing to close it with. `base_bridge` turns `/cmd_vel` into per-side
PWM through a calibrated deadband + gain model, plus a trim on yaw rate
measured by the lidar odometry (or a faster PI loop on a gyro, if one is
fitted). The two sides of a TT-motor car never run at quite the same speed,
and without that correction "straight" curves.

## Startup order

slam_toolbox, Nav2 and the drivers all start together, but Nav2's lifecycle
manager doesn't activate its servers by itself: `nav_starter` waits until
`map → base_footprint` can be looked up, then starts them. (Activated too
early, the costmaps fail and the whole Nav2 bringup aborts, which in
simulation happened whenever SLAM was a little slow to start.) The mission
manager waits for Nav2 and the explorer's services before it moves.

## Odometry without encoders

```
/scan ──► deskew ──► point-to-line ICP vs keyframe ──► pose (odom → base_footprint) + velocity
            ▲               ▲ guess
            └── smoothed last velocity + change in applied PWM (or a gyro, if fitted)
```

`scout_odometry/laser_odometry` (C++, `icp2d.cpp`):
- **Keyframes:** every scan is matched to the last keyframe (new keyframe
  every 15 cm or 0.2 rad), not to the previous scan, so noise doesn't add up
  scan by scan.
- **Point-to-line** residuals against surface normals estimated by PCA. The
  neighbourhood for normals grows with range: at 4 m a C1 scan (720 beams) has
  points 3.5 cm apart (7 cm when this was written for 360), and a fixed 10 cm radius left distant walls unmatched
  (caught by a unit test).
- **Robust:** Huber loss; a shrinking correspondence gate; matches rejected
  if inliers < 35%, RMS > 6 cm, or the implied speed is impossible.
- **Deskew:** the C1 takes 0.1 s per turn; at 0.8 rad/s that smears a scan by
  4.6°. Each beam is moved back to the scan's start time using the gyro and the
  forward speed. rplidar_ros puts the *newest* beam at index 0, which the
  deskew accounts for (`scan_index_time_reversed`).
- **Degeneracy:** in a long featureless corridor the translation block of the
  ICP Hessian is near-singular along the corridor. The solver then updates
  only the constrained directions and keeps the prediction along the corridor
  (solution remapping), and the published covariance says "unknown" along it,
  so the EKF leans on the other inputs there.

Without an IMU, the scan matcher's own pose *is* the odometry: it publishes
`odom → base_footprint` at each scan, plus a prediction for "now" at 50 Hz so
sonar pings, drop events and Nav2 never ask TF for a time it doesn't have yet.
With an IMU (`imu:=true`), robot_localization fuses the laser twist, the gyro
and the PWM model's forward speed instead.

Running without a gyro took three fixes, all found with `odom_check`:
- **An EKF re-integrating the 10 Hz laser velocities drifted** (40-60 cm, 40°
  after the square) even while the laser's own pose stayed within a few cm:
  every update that arrived late during a spin left it integrating a stale
  rate. So without a gyro there is no EKF.
- **The turn rate used to deskew each scan fed back on itself.** The last raw
  estimate deskewed the next scan; a slightly high rate skewed it one way, its
  match came out low, and so on, flipping sign every scan and growing until a
  match failed and froze 20-90° of error in. The rate is now smoothed (like the
  forward speed, for the same reason), changes in the applied PWM are added on
  top so turns still show up at once, a mediocre match is retried from two
  other starting guesses, and an excellent match to the keyframe is trusted
  even when it contradicts the previous estimate.
- **A proportional heading loop on the lidar's turn rate oscillated** (the
  measurement is 10 Hz and ~0.17 s old). Without a gyro the loop is only a slow
  integral trim, kept between moves, since it is the motors' left/right
  mismatch.

**What broke, and the numbers.** `ros2 run scout_sim odom_check` drives a 1 m
square and a full spin in the simulator and compares against ground truth.

| Version | Laser odometry error | EKF error |
|---|---|---|
| first try | meters | 10-66 cm |
| sim on its own clock (WSL clock steps fixed) | 25-100 cm | 9-21 cm, 2° |
| deskew + prediction with no sideways velocity | **0.3-2.5 cm, < 1°** | 4-9 cm, 4° |
| PWM prior made honest (weak) | 1-2.5 cm | **1-4 cm, 1-4°** |
| **no IMU** (the stock car): smoothed rate, PWM-change prior, no EKF | **0.2-1.6 cm, < 1°** (3 runs) | (no EKF) |

The middle row was a feedback loop worth remembering: the matched *sideways*
velocity (noise, for a car) fed the next scan's deskew, which distorted that
scan sideways, which produced the opposite sideways error, so the estimate
oscillated and grew. A car can't move sideways, so the motion model now uses
only the smoothed forward speed and the turn rate. And the PWM prior: claiming
3-7 cm/s accuracy for an open-loop motor model made the EKF three times worse
than the laser alone. It now claims 10 cm/s + 50%, which only matters when the
laser can't tell.

## Hazards: memory for what the lidar can't see

The lidar can't keep a drop-off or a glass panel in the costmap even after
something else has found it: the next scan looks straight over the stairwell
or through the glass and the obstacle layer **clears** the cells. So hazards
live in their own place:

```
safety_supervisor ──DropEvent──┐
                               ├──► hazard_mapper ──/hazards/cloud──► HazardLayer (Nav2 plugin)
/sonar/range + /scan ──────────┘    (memory, save/load)               lethal, in every costmap,
                                                                      never cleared, then inflated
```

**Drop-offs and tape.** When the supervisor reports a drop (and it wasn't the
robot being lifted, or the dock strip), the mapper looks up where the sensors
that fired were at that instant (TF at the event's timestamp), and marks a
32 cm × 7.5 cm band across the robot's direction of travel, starting 5 cm past
them. The costmap inflates it like a wall. (It first started 1.5 cm past the
sensors, which is inside the robot's own padded footprint: the robot was then
"in collision" with the hazard it had just found, and Nav2 refused every
move, backing away included. The simulator showed it as a robot frozen at
the edge of every drop it discovered.) The planner then can't route across it, and
the frontier search, which runs on that same costmap, can't see frontiers
behind it.

**Glass and low obstacles: the sonar vs the lidar.** Every sonar echo is
checked against the latest scan **across the whole sonar cone** (HC-SR04,
~15°) as seen from the lidar. If every lidar beam in that cone reaches farther
than the echo point plus 15 cm, the sonar found something the lidar can't:
glass, or something below the scan plane. One echo isn't trusted. It adds
evidence to a 5 cm grid, spread across the beam's arc (the echo came from
*somewhere* on it). Echoes that pass through a cell remove evidence. Three
units make a hazard, and below 0.8 it's dropped again (a foot that moved). No
echo removes nothing, since glass seen at an angle reflects the sound away.

Checking over the whole cone matters: with only the beam's center, the edge of
a door frame (in the cone, missed by the center ray) would mark a phantom
obstacle in every doorway.

The raw sonar is **not** a costmap layer. Nav2's RangeSensorLayer was in the
local costmap at first; it paints every echo as a 15° arc, and an echo off a
corner puts lethal cells in free space beside it. In simulation that left the
robot stuck in a 60 cm gap next to a table: the global planner (no sonar)
found a way out, the controller saw "collision ahead" on every try. Close
calls are covered by the collision monitor (which takes the sonar directly)
and the Uno's 6 cm reflex.

**Persistence.** `hazards.yaml` is saved with the map. Pass it back
(`hazard_file:=...`) to navigate a known house with its hazards.

## Exploration

`scout_explore` (C++), once a second and right after a new hazard:
1. **One Dijkstra pass** from the robot over the global costmap (cells up to
   cost 98; steps cost more near obstacles). This gives reachability and path
   length to every cell at once. A frontier behind a wall, a drop-off band or
   a tape line is unreachable and never considered.
2. **Frontier cells:** reached, with an unknown neighbour. They're clustered
   8-connected, and long clusters are split into ≤ 1.2 m pieces so a big open
   edge gives several goals. Noise is filtered by size (≥ 20 cm) and by unknown
   area behind it (≥ 0.08 m²; a single unknown pixel in a SLAM map makes a
   4-cell frontier, caught by a unit test).
3. **Goal** = the piece's cell nearest its centroid that's out of the walls'
   inflation, pulled 15 cm back along the path into known space.
4. **Score** = unknown area within 1 m + 0.5 × frontier length − path length
   − 0.4 × turn needed. The current goal is kept unless another beats it by a
   margin (no dithering between two similar frontiers).
5. **Drop the goal as soon as its frontier is gone.** There's no need to
   arrive: the lidar has seen it.
6. Failures: Nav2 aborting twice on the same place, or no progress for 20 s,
   blacklists it for 5 minutes. Done = no reachable frontier for 4 cycles in a row.

Exploration uses a goal checker that ignores heading, so there's no time
wasted turning to face each frontier. The dock approach asks for the precise
one (`goal_checker_selector`).

## Safety, in layers

| Layer | Where | Reacts to | Latency |
|---|---|---|---|
| Drop-off reflex | Uno | any line sensor dark/void | ~5 ms |
| Watchdog | Uno | no command for 300 ms | 300 ms |
| Sonar reflex | Uno | < 6 cm straight ahead | ~40 ms |
| Safety supervisor | Pi | classifies the drop, backs off a measured 20 cm, holds still if lifted | ~50 ms |
| Collision monitor | Nav2 | lidar + sonar points in the path in the next 1 s | 20 Hz |
| Hazard layer | Nav2 | every remembered hazard is lethal + inflated | planning |
| No spin recoveries | BT | a spin swings the car's nose over unchecked floor | n/a |

Every velocity source, teleop included, goes through twist_mux and then the
collision monitor; the supervisor has the highest priority.

## Mission and docking

The dock is a strip of black tape. The car starts with its line sensors on
the strip's front end, the strip running back under it. `mission_manager`:
1. records home and publishes a "dock zone" polygon (inside it, dark floor is
   the strip, not a hazard, and the supervisor suspends the Uno's reflex
   instead of reacting);
2. rolls off the strip;
3. explores;
4. drives to 40 cm behind home with the precise goal checker;
5. finds the strip (creep forward, then sweep the nose ±), follows it with the
   line sensors alone, and stops when all three run off its end together
   (within 2 cm of travel; one at a time means it slid off a side);
6. saves everything.

At that point the car is physically back where it started, to about the
strip's tolerance (~2 cm), so **the pose SLAM reports there is SLAM's drift**,
measured against the physical world rather than against SLAM itself. It goes
in `mission_report.yaml` as `slam_drift`.

## The simulator, and why it sits at the serial port

```
 real code:  Nav2 · SLAM · EKF · laser_odometry · hazards · explorer · mission · base_bridge
                                                                                  │ pty, real protocol
 real code:                                                  firmware core (linked in)
 simulated:                            motors · world · lidar · sonar · line sensors · (IMU, if enabled)
```

`scout_sim` replaces only what can't run on a PC. `base_bridge` opens a
virtual serial port and talks the real protocol to the **actual firmware
logic** (`fw_core.cpp`, linked straight into the simulator), so reflexes,
the watchdog, debouncing and the sonar sweep are the code that runs on the Uno.
The world is 2D segments and polygons with the hard cases built in: a
stairwell the lidar sees as floor, a glass wall it sees through, boxes under
its scan plane, tape across a doorway. The motors are deliberately *not* the
model base_bridge assumes (different deadbands and gains per side, skid on
turns, lag), and the lidar reproduces the C1 driver's format, including
newest-beam-first ordering and per-beam motion during a sweep.

The simulator publishes `/clock` from its fixed-step loop and everything runs
on sim time in sim mode. That fixed two problems on WSL2, whose wall clock
steps back by up to a second every few seconds: scans with timestamps out of
order (laser odometry divided by a near-zero dt), and slam_toolbox's TF
republishing loop, which waits on the system clock, oversleeping.

`ros2 run scout_sim evaluate` scores a run against ground truth: localization
error, coverage of the true floor, which real hazards ended up in the hazard
map, false alarms, collisions, falls.

## Other things the simulator caught

- `twist_mux` on Jazzy defaults to `TwistStamped`; Nav2 publishes `Twist`. The
  topic types silently didn't match and nothing moved (`use_stamped: false`).
- The simulated lidar reported objects closer than 15 cm as "no return".
  Costmaps treat that as free space to the horizon, so the robot erased the
  table it was next to and drove into it. The real C1 measures from 5 cm and
  rplidar_ros publishes those ranges (consumers ignore them); the sim now does too.
- **Every 30 seconds, every Nav2 action failed.** slam_toolbox stamps
  `map → odom` a little ahead of its last scan and republishes it from a loop
  that sleeps on the *system* clock. WSL2's system clock steps back about
  1.5 s (two jumps) every 30 s, so that loop went silent for 1.5 s, the
  transform aged past "now", and every TF lookup in Nav2 failed at once: an
  aborted goal every 30 s, like clockwork. In simulation the transform is now
  stamped 2 s ahead (`slam.launch.py`); the real robot keeps 0.5 s. Finding it
  took a clock-step logger and a TF-gap logger side by side.
- The explorer and the mission now retry after a pause instead of giving up on
  the first failure, so a transient problem costs seconds instead of a goal.
- **Boxed in by its own hazards.** After finding a drop-off the supervisor backed
  off for a fixed time, which with the real (slower than modeled) motors came to
  ~9 cm. Too close to turn around: a turn in place sweeps the chassis corners
  ~17 cm out, into the band just marked, so the controller refused every turn
  and backing up hit an older band. The backoff is now a measured 20 cm along
  the path it came by (odometry), and the mission backs up a little before
  retrying a failed navigation.
- **Wedged in a 35 cm gap.** A 16 cm car technically fits; with encoderless
  tracking and a skid-steer's swing it scraped and stuck. Wider, slower-decaying
  inflation and 2 cm footprint padding make the planner pay for tight gaps, and
  the explorer weighs path cost near obstacles more, so it prefers open routes.
- **Docking followed the wrong reference.** Line following plus a heading hold
  toward SLAM's home heading fought each other when SLAM's yaw was a few degrees
  off, and the car slid off the strip's side, which looked like its end. It now
  steers by the line alone and accepts "end of strip" only when all three
  sensors leave the tape within 2 cm of travel. In simulation it then stopped
  3.5 cm from its true start pose, which bounds what the drift measurement means.
- **Corner sensors in line with the wheels aren't enough.** Driving almost
  parallel to an edge and drifting toward it, the wheel and a sensor at the same
  lateral offset reach the edge together. They go 1.3 cm outboard now.

## Known limitations

The car can't measure its own motion (no encoders, no IMU), so the lidar is
its only motion sensor. That sets the first three:

- **Featureless spaces.** A long blank corridor, walls beyond 12 m, or glass,
  mirrors and black surfaces give scan matching little to hold. Along a
  degenerate corridor only the motor model's guess remains, and it drifts.
  An IMU (`imu:=true`) would hold heading through such stretches.
- **No collision or stall sensing.** Wheels spinning against something look
  like driving until the lidar shows no motion. Anything below the lidar and
  outside the sonar's 15° beam can be hit.
- **Straight lines are approximate.** The heading trim learns the motors'
  mismatch over a few seconds from a delayed, 10 Hz turn rate; Nav2's path
  tracking corrects the rest. Calibrate the motors (BRINGUP phase 5).
- **Steep approaches to a drop-off** (> ~36° off straight-on, counting the
  stopping distance) can put a front wheel over the edge before a line sensor
  sees it. The simulator reproduced it: a fall at 41° in the studio. Fit the
  corner sensors: with them, the same run found the edge twice and didn't fall.
- **Drop-offs the lidar sees as floor stay "floor" until the robot finds
  them.** If no frontier leads it there, it never does, and the map shows a
  stairwell as open floor. Hazards are only as complete as the robot's driving.
- **V2/V3 can't tell tape from a drop-off.** Both are no-go, which is safe,
  but the report can't say which.
- **Hazards are anchored in the map frame.** A big loop closure moves the map
  under them by however much SLAM corrects (usually a few cm).
- **Sonar is specular:** glass at a steep angle gives no echo. It's found
  when approached head-on, which the explorer usually does sooner or later.
- **Picking the robot up and putting it elsewhere** (kidnapping) confuses
  SLAM. The mission pauses while it's lifted but can't relocalize globally.
- **No battery sense on V2/V3** unless you add the two-resistor divider
  (profiles.h). The mission has a time limit instead.

## Decision log

| Decision | Alternatives | Why |
|---|---|---|
| Velocity loop on the Pi | on the Uno | the Uno has no motion sensor to close a loop with |
| Own laser odometry | rf2o, slam-only | full control of covariance and degeneracy, works with or without a gyro, unit-tested; rf2o's ROS 2 port is unmaintained for Jazzy |
| No IMU required | a gyro breakout | the stock V2/V3 car has none; lidar odometry with a PWM-change prior matched the gyro version in simulation |
| ASCII protocol + XOR checksum | binary/COBS, micro-ROS | readable in a serial monitor, typeable by hand, plenty fast (≈ 25% of 115200); micro-ROS doesn't fit an ATmega328 |
| Custom costmap layer for hazards | keepout filter, second static layer | filters run after inflation (hazards wouldn't be inflated); a second static layer resizes the master costmap and races the SLAM map |
| Frontier search on the costmap | on the raw SLAM map | inflation and hazards are already in it, so unreachable frontiers vanish by construction |
| RPP controller | MPPI, DWB | light on the Pi, tracks well with imprecise speed control, never reverses unless told |
| Simulate at the serial port | Gazebo | the firmware logic runs too; no 3D engine needed to test a 2D robot; fast to iterate |
| Sim time in simulation | wall time | WSL2's wall clock steps; sim time can't |
| C++ for every node | Python for the drivers, mission and simulator | one language and toolchain; the 50 Hz serial bridge and the 250 Hz simulator loop are cheap on the Pi; the simulator links the firmware core directly instead of loading it through ctypes; the type checker catches what used to be runtime crashes (a `numpy.bool_` in a `bool[5]` message field once killed the Python safety supervisor) |
