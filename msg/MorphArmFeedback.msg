uint64 timestamp        # publication time since boot (us)
uint64 timestamp_sample # measurement time on the PX4 time base (us)
float32[2] angle        # left, right (rad), zero at full extension
uint8 valid_mask        # bit 0 left, bit 1 right; clear on stale or faulty channel
