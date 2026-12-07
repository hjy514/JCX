std_msgs/Header header

uint8 GEAR_NEUTRAL=0
uint8 GEAR_FORWARD=1
uint8 GEAR_REVERSE=2

# High-level command. The motion controller closes both longitudinal speed and
# articulated steering position before emitting one DriveCommand.
bool enable
bool steering_enable
uint8 gear
float32 target_speed_kph
float32 target_articulation_angle_deg
