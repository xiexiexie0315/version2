uint8 UNKNOWN = 0
uint8 CENTERING = 1
uint8 FOLDING = 2
uint8 TUNNEL_READY = 3
uint8 UNFOLDING = 4
uint8 NORMAL_READY = 5
uint8 FAULT = 6

uint8 ERROR_NONE = 0
uint8 FEEDBACK_TIMEOUT = 1
uint8 CENTER_TIMEOUT = 2
uint8 FOLD_TIMEOUT = 3
uint8 POWER_DISABLED = 4
uint8 NOT_CONFIGURED = 5
uint8 TRANSITION_TIMEOUT = 6
uint8 POSTURE_DEVIATION = 7

builtin_interfaces/Time stamp
uint8 tid
uint8 command
uint8 state 0
uint8 error_code 0
bool feedback_ready false
