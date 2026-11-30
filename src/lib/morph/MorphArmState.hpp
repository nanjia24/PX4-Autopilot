#pragma once

#include <cmath>
#include <uORB/topics/morph_arm_feedback.h>
#include <uORB/topics/morph_arm_setpoint.h>
#include <uORB/topics/morph_operation.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/distance_sensor.h>

namespace morph
{
// Range projection validity is independent of the flight controller tilt limits.
inline bool attitudeOk(float tilt_cos) { return std::isfinite(tilt_cos) && tilt_cos > 0.906f; }

inline bool downwardRange(const distance_sensor_s &r, uint64_t now)
{
	return r.timestamp && r.timestamp <= now && now - r.timestamp < 100000
	       && r.orientation == distance_sensor_s::ROTATION_DOWNWARD_FACING && r.signal_quality != 0
	       && std::isfinite(r.current_distance) && r.current_distance > 0.f
	       && r.current_distance >= r.min_distance && r.current_distance <= r.max_distance;
}

// Only these modes guarantee the position controller's grounded takeoff gate.
// Offboard/external modes can change control levels without a navigation-state change.
inline bool groundModeNeedsOpenArms(uint8_t nav_state)
{
	switch (nav_state) {
	case vehicle_status_s::NAVIGATION_STATE_ALTCTL:
	case vehicle_status_s::NAVIGATION_STATE_POSCTL:
	case vehicle_status_s::NAVIGATION_STATE_POSITION_SLOW:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_LAND:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_RTL:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_PRECLAND:
		return false;

	default:
		return true;
	}
}

inline bool takeoffActive(const morph_operation_s &operation, uint8_t nav_state, bool failsafe)
{
	return operation.action == morph_operation_s::TAKEOFF && !failsafe
	       && (nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF
		   || (operation.takeoff_hold && nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER));
}

inline bool openingConfirmed(const morph_arm_setpoint_s &setpoint, uint64_t operation_stamp, uint64_t now)
{
	return setpoint.timestamp >= operation_stamp && setpoint.timestamp <= now
	       && now - setpoint.timestamp < 150000 && setpoint.phase == morph_arm_setpoint_s::PHASE_FLIGHT;
}

inline bool healthy(const morph_arm_feedback_s &f, uint64_t now)
{
	return f.valid_mask == 3 && f.timestamp_sample && f.timestamp_sample <= now && now - f.timestamp_sample < 150000
	       && std::isfinite(f.angle[0]) && std::isfinite(f.angle[1])
	       && f.angle[0] >= -0.03f && f.angle[0] <= 1.08f && f.angle[1] >= -0.03f && f.angle[1] <= 1.08f
	       && std::fabs(f.angle[0] - f.angle[1]) <= 0.09f;
}

inline bool at(const morph_arm_feedback_s &f, uint64_t now, float goal, float tolerance = 0.035f)
{
	return healthy(f, now) && std::fabs(f.angle[0] - goal) <= tolerance && std::fabs(f.angle[1] - goal) <= tolerance;
}

inline bool takeoffComplete(const morph_arm_feedback_s &feedback, const morph_arm_setpoint_s &setpoint,
			    const morph_operation_s &operation, uint64_t now, bool landed)
{
	return operation.action == morph_operation_s::TAKEOFF && !landed
	       && openingConfirmed(setpoint, operation.timestamp, now) && at(feedback, now, 0.f);
}
}
