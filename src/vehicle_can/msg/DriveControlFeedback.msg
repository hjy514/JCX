std_msgs/Header header

bool switch_feedback_valid
bool steering_feedback_valid
bool pedal_feedback_valid
bool all_valid

# Echoed command/switch states from Remote_state1_feedback.
bool engine_start_switch
bool engine_stop_switch
bool neutral_request
bool manual_auto_switch
bool front_light_switch
bool rear_light_switch
bool high_low_beam_switch
bool power_on_f3_switch
bool gear_up_request
bool gear_down_request
bool left_turn_light_request
bool right_turn_light_request
bool reverse_light_request
bool horn_request
bool forward_request
bool reverse_request
bool parking_brake_request
bool emergency_stop

# Echoed control values from Remote_state2/3_feedback.
uint16 steering_raw
float32 steering_percent
uint16 boom_raw
uint16 bucket_raw
float32 throttle_percent
float32 brake_percent
