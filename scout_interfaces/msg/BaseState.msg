# Everything the Uno reports, 50 times a second.
std_msgs/Header header

uint8 IR_FLOOR=0   # light floor under the sensor
uint8 IR_LINE=1    # dark tape (analog sensors only)
uint8 IR_VOID=2    # nothing reflects: drop-off or lifted (analog sensors only)
uint8 IR_DARK=3    # digital sensors: tape or drop-off, they can't tell which

uint16 FLAG_DROP=1          # a line sensor sees VOID or DARK (debounced)
uint16 FLAG_FWD_BLOCKED=2   # the Uno is zeroing forward wheel commands
uint16 FLAG_WATCHDOG=4      # the Uno got no motor command recently
uint16 FLAG_ESTOP=8
uint16 FLAG_OVERRIDE=16     # IR reflex suspended by the Pi
uint16 FLAG_SONAR_BLOCK=32
uint16 FLAG_LOW_BATT=64
uint16 FLAG_CRIT_BATT=128
uint16 FLAG_LINE=256
uint16 FLAG_BUTTON=512
uint16 FLAG_RX_ERROR=1024

# Line sensors: 0 left, 1 middle, 2 right (the kit's module), then the optional
# corner modules 3 front-left, 4 front-right (zero when corner_sensors is false).
uint16[5] ir_raw
uint8[5] ir_class    # IR_* per sensor
bool corner_sensors
uint16 flags
int16 pwm_left       # PWM the Uno is actually applying (after reflexes)
int16 pwm_right
float32 battery_voltage  # NaN when the kit has no battery sense
uint32 mcu_ms
bool connected
