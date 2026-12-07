std_msgs/Header header

uint8 GEAR_NEUTRAL=0
uint8 GEAR_FORWARD=1
uint8 GEAR_REVERSE=2

# Must be refreshed continuously. The target speed is a non-negative
# magnitude; gear selects forward/reverse. For arming, publish neutral and 0.
bool enable
uint8 gear
float32 target_speed_kph

# Passed through to DriveCommand. Keep at 0 until steering control is ready.
float32 steering_percent
