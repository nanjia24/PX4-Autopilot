# Commander request for the multicopter Flip setpoint producer.
uint64 timestamp
uint64 started
uint64 deadline
float32 rate_rad_s
float32 throttle_stick
float32[3] entry_position # local NED target at direction acceptance, NaN for unused axes
uint8 entry_mode
uint8 axis # 0 roll, 1 pitch
int8 direction # body-axis rotation sign
bool standby_height_hold # Center the climb-rate command while waiting in Altitude or Position
bool endpoint # Guided upward entry in Position or Altitude
uint8 abort_reason # McFlipStatus.REASON_*
uint8 xy_reset_counter
uint8 z_reset_counter
bool terminal_return # Fly the small-tilt terminal arc before handoff

uint16 MAV_CMD_USER_1 = 31010 # Custom command, param1 is requested switch level (0 or 1)
uint16 COMMAND_SELECTOR = 1701 # MAV_CMD_USER_1 param2 for the Flip switch

# Separate Position terminal-correction budget, starting when STATE_RETURN is entered.
uint32 RETURN_TIMEOUT_US = 5000000

uint32 POP_UP_TIMEOUT_US = 900000
