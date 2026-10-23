# Pi ↔ Uno serial protocol (version 1)

USB serial, 115200 8N1. ASCII, one frame per line, so you can watch it in any
serial monitor and type commands by hand.

```
$<body>*<XX>\n     XX = XOR of every byte of <body>, two uppercase hex digits
!<body>\n          host -> Uno only, no checksum (for typing by hand)
```

Example: `$M,120,120*4D` drives both sides forward at PWM 120 (works only while
commands keep coming, see the watchdog). By hand: `!M,120,120`, then
`!M,0,0`. A frame with a bad checksum is dropped and answered with `$W,2`.

The Uno resets when the port opens (that's how Arduinos work) and sends `$H`
about 1.5 s later; the Pi also sends `$Q` until it hears `$H`.

## Pi → Uno

| Frame | Meaning |
|---|---|
| `M,<left>,<right>` | Wheel PWM, −255..255, positive = forward. Send at least every `WDG` ms or the motors stop. |
| `S,<center>,<half>,<step>` | Sonar sweep in degrees from straight ahead (+ = left). `half` = 0: fixed at `center`. Limited to ±80°. |
| `C,<KEY>,<value>` | Set a config value (table below). Answered with `K,<KEY>,<value>`. |
| `O,<ms>` | Suspend the line-sensor reflex for up to 3000 ms; speed is capped at `CRP` meanwhile. For crossing the dock strip. |
| `E,<0\|1>` | Software e-stop: 1 latches the motors off, 0 releases. (V4: the mode button toggles it too.) |
| `Q` | Query: the Uno answers with `H` and every `K`. |

## Uno → Pi

| Frame | Rate | Meaning |
|---|---|---|
| `H,<fw>,<proto>,<profile>,<features>` | at boot and on `Q` | features bits: 1 analog line sensors, 2 battery sense, 4 button, 8 corner sensors |
| `T,<ms>,<ir0>..<ir4>,<cls>,<flags>,<pwmL>,<pwmR>,<vbat_mV>` | 50 Hz | Line sensors raw (left, middle, right, corner left, corner right; 0..1023 analog or 0/1 digital, 0 if absent), their classes (2 bits each, sensor 0 in the low bits: 0 floor, 1 line, 2 void, 3 dark), flags, the PWM actually applied, battery mV (0 if not measured) |
| `R,<ms>,<angle_cdeg>,<range_mm>` | every ping (~13-20 Hz) | Sonar: servo angle in hundredths of a degree (+ = left), range in mm (0 = no echo) |
| `K,<KEY>,<value>` | after `C`/`Q` | Config echo |
| `W,<code>` | on error | 1 line too long, 2 bad checksum, 3 unknown command, 4 bad arguments |

### Flags

| Bit | Name | Meaning |
|---|---|---|
| 0 | DROP | a line sensor sees void/dark (debounced `IRT` ms; clears after 50 ms of floor) |
| 1 | FWD_BLOCKED | positive wheel commands are being zeroed (drop or sonar reflex) |
| 2 | WATCHDOG | no `M` for `WDG` ms: motors off |
| 3 | ESTOP | e-stop latched |
| 4 | OVERRIDE | `O` active |
| 5 | SONAR_BLOCK | something within `SON` mm in the forward ±20° |
| 6 | LOW_BATT | below `VLO` for 2 s |
| 7 | CRIT_BATT | below `VCR` for 2 s: motors disabled until reset |
| 8 | LINE | an analog sensor sees tape (no reflex; the Pi decides) |
| 9 | BUTTON | button held |
| 10 | RX_ERROR | a bad frame arrived in the last second |

### Config keys

| Key | Default | Meaning |
|---|---|---|
| `WDG` | 300 | watchdog, ms |
| `RMP` | 1500 | acceleration limit, PWM/s (slowing down is never limited) |
| `FLG` | 0 | motor wiring: 1 invert left, 2 invert right, 4 swap sides, 8 swap the L298N enable pins |
| `IRE` | 1 | line-sensor reflex on/off |
| `IRP` | 0 | digital sensors: pin level that means dark (ELEGOO V2/V3 module: 0) |
| `IRL` | 250 | analog: raw ≥ this is line (ELEGOO V4 firmware uses 250) |
| `IRV` | 950 | analog: raw ≥ this is void (ELEGOO V4 firmware uses 950) |
| `IRT` | 4 | drop debounce, ms |
| `SON` | 60 | sonar reflex distance, mm (0 = off) |
| `SCN` | 90 | servo command that points the sonar forward |
| `SSG` | 1 | +1 if a bigger servo command turns the sonar left |
| `CRP` | 130 | PWM cap while the reflex is overridden |
| `VLO` | 6800 | low battery, mV |
| `VCR` | 6200 | critical battery, mV |
| `MXP` | 255 | PWM limit |
| `IRC` | 1 | corner modules: level that means dark (TCRT5000 boards: 1) |

## What the Uno does on its own

Every loop (~1 kHz): read the line sensors; classify and debounce; if the
reflex is on, not overridden, and any sensor sees void/dark, zero every
**positive** wheel command (reversing away is always allowed); zero
everything on watchdog, e-stop or critical battery; ramp up speed at `RMP`,
stop instantly. The sonar sweep runs here too: move the servo, wait for it to
settle (15 ms + 3 ms per degree), ping, time the echo with a pin-change
interrupt (no blocking), report, next angle.
