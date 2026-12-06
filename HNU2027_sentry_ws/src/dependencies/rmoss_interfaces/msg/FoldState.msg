# Actual posture, derived from fresh fold joint feedback.
uint8 UNKNOWN = 0
uint8 UNFOLDED = 1
uint8 FOLDING = 2
uint8 FOLDED = 3
uint8 UNFOLDING = 4
uint8 FAULT = 5

uint8 ERROR_NONE = 0
uint8 FEEDBACK_TIMEOUT = 1
uint8 MOTION_TIMEOUT = 2
uint8 POWER_DISABLED = 3
uint8 POSTURE_DEVIATION = 4
uint8 POSTURE_FAULT = 5

# Measurement time; publication does not refresh this stamp.
builtin_interfaces/Time stamp
uint8 tid
uint8 state 0
uint8 error_code 0
float64 position
float64 velocity
