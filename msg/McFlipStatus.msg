# Flip setpoint producer progress and final result.
uint64 timestamp
uint64 started
float32 rotation_rad # signed rotation travelled along the requested body axis
float32 thrust # positive normalized thrust magnitude
uint8 state
uint8 reason
uint8 axis # 0 roll, 1 pitch
int8 direction
bool terminal_return # Latched Position return profile for handoff
bool expected_tilt # bounded maneuver or recovery with a fresh attitude solution

uint8 STATE_PREPARE = 0
uint8 STATE_START = 1
uint8 STATE_ROLL = 2
uint8 STATE_PITCH_A = 3
uint8 STATE_PITCH_B = 4
uint8 STATE_RECOVER = 5
uint8 STATE_ABANDON = 6
uint8 STATE_FINISHED = 7
uint8 STATE_RECOVERY_FAILED = 8
uint8 STATE_RETURN = 9 # Post-spin position and velocity correction

uint8 REASON_NONE = 0
uint8 REASON_SWITCH = 1
uint8 REASON_STICK = 2
uint8 REASON_RC_LOSS = 3
uint8 REASON_MODE_CHANGE = 4
uint8 REASON_TIMEOUT = 5
uint8 REASON_ESTIMATOR = 6
uint8 REASON_SAFETY = 7
uint8 REASON_CONTROLLER = 8
uint8 REASON_ALTITUDE = 9
uint8 REASON_TRACKING = 10
