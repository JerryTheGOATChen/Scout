#!/usr/bin/env bash
# Log the Pi 5's power use once a second while the robot runs (docs/BRINGUP.md).
#   ./scripts/power_log.sh            # print to the terminal
#   ./scripts/power_log.sh run.csv    # also save a CSV
# soc_w is what the Pi's power chip measures on its own rails; USB devices
# (lidar ~1.2 W) come on top. in_v is the supply voltage: below ~4.65 V the
# Pi throttles. throttled != 0x0 means it has undervolted or throttled since boot.
set -euo pipefail
OUT="${1:-}"
HDR="time,in_v,soc_w,cpu_pct,temp_c,arm_mhz,throttled"
echo "$HDR"
[ -n "$OUT" ] && echo "$HDR" > "$OUT"

read -r _ u0 n0 s0 i0 w0 q0 sq0 _ < /proc/stat
while true; do
  sleep 1
  read -r _ u1 n1 s1 i1 w1 q1 sq1 _ < /proc/stat
  busy=$(( (u1+n1+s1+q1+sq1) - (u0+n0+s0+q0+sq0) ))
  total=$(( busy + (i1+w1) - (i0+w0) ))
  cpu=$(( total > 0 ? 100 * busy / total : 0 ))
  u0=$u1 n0=$n1 s0=$s1 i0=$i1 w0=$w1 q0=$q1 sq0=$sq1

  # pmic_read_adc lists each rail twice: NAME_A current(..)=xA and NAME_V volt(..)=yV
  read -r in_v soc_w < <(vcgencmd pmic_read_adc | awk -F'[ =]+' '
    /current/ { sub(/_A$/, "", $2); gsub(/A/, "", $4); amps[$2] = $4 }
    /volt/    { sub(/_V$/, "", $2); gsub(/V/, "", $4); volts[$2] = $4 }
    END {
      for (r in amps) if (r in volts) w += amps[r] * volts[r]
      printf "%.2f %.2f\n", volts["EXT5V"], w
    }')
  temp=$(awk '{printf "%.1f", $1/1000}' /sys/class/thermal/thermal_zone0/temp)
  mhz=$(( $(vcgencmd measure_clock arm | cut -d= -f2) / 1000000 ))
  thr=$(vcgencmd get_throttled | cut -d= -f2)

  line="$(date +%T),$in_v,$soc_w,$cpu,$temp,$mhz,$thr"
  echo "$line"
  [ -n "$OUT" ] && echo "$line" >> "$OUT"
done
