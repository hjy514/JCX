std_msgs/Header header

uint8 GEAR_NEUTRAL=0
uint8 GEAR_FORWARD=1
uint8 GEAR_REVERSE=2

# The command must be refreshed continuously.  enable=false requests the
# configured fail-safe command and does not arm the transmitter.
bool enable
uint8 gear
float32 steering_percent
float32 throttle_percent
float32 brake_percent

# These are switch requests from Remote_state1, not measured actuator states.
bool engine_start_switch
bool engine_stop_switch
bool manual_auto_switch
bool power_on_f3_switch
bool parking_brake_request
bool emergency_stop
bool gear_up_request
bool gear_down_request

# Remote_state1 light/horn switches from the autonomous-control sheet. These
# fields are switch press signals (0=released, 1=pressed), not measured states.
bool front_light_switch
bool rear_light_switch
bool high_low_beam_switch
bool left_turn_light_request
bool right_turn_light_request
bool reverse_light_request
bool horn_request
