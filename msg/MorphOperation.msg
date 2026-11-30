uint64 timestamp
uint8 action
uint8 MANUAL = 0
uint8 TAKEOFF = 1
uint8 LAND = 2
float32 angle # manual target in rad, NaN captures current position
bool takeoff_hold # authorized automatic Takeoff-to-Hold continuation after confirmed climb

# Project assignment of MAV_CMD_USER_1 through MAV_CMD_USER_3
uint16 CMD_TAKEOFF = 31010
uint16 CMD_LAND = 31011
uint16 CMD_ANGLE = 31012
