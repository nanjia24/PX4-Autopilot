uint64 timestamp        # publication time since boot (us)
float32[2] angle        # left, right (rad), zero at full extension
float32 rate_limit      # maximum joint reference speed (rad/s)
uint8 phase
uint8 PHASE_GROUND = 0
uint8 PHASE_OPENING = 1
uint8 PHASE_FLIGHT = 2
uint8 PHASE_PRELAND = 3
uint8 PHASE_FINAL = 4
uint8 PHASE_HOLD = 5
uint8 PHASE_BENCH = 6
