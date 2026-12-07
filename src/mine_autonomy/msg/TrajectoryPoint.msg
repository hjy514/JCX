uint8 GEAR_NEUTRAL=0
uint8 GEAR_FORWARD=1
uint8 GEAR_REVERSE=2

# Vehicle-body pose at this point. For a reverse route, yaw points in the
# direction the vehicle body faces, not the direction in which it travels.
geometry_msgs/Pose pose

# Non-negative speed magnitude. gear carries the travel direction.
float32 target_speed_kph

# Signed geometric curvature in the route's direction of travel.
float32 curvature
uint8 gear
bool stop

