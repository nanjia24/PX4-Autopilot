/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once
#include <cmath>

namespace flip_height
{
// Physical body-axis specific force, shared by both axes and the admission model.
constexpr float gravity = 9.80665f;
inline float from_specific_force(float hover, float specific_force)
{
	if (!std::isfinite(hover) || !std::isfinite(specific_force) || hover <= 0.f || hover > 1.f
	    || specific_force < 0.f) {
		return NAN;
	}

	return std::fmin(hover * specific_force / gravity, 1.f);
}
// Pilot collective is expressed as specific force relative to the hover reference.
// Neutral Position/Altitude collective is one g; zero manual collective stays finite.
inline float boosted(float hover, float collective_force = gravity)
{
	if (!std::isfinite(collective_force) || collective_force < 0.f) {
		return NAN;
	}

	return from_specific_force(hover, std::fmax(collective_force - gravity + 2.10f * gravity, 0.f));
}
inline float reduced(float hover, float collective_force = gravity)
{
	if (!std::isfinite(collective_force) || collective_force < 0.f) {
		return NAN;
	}

	return from_specific_force(hover, std::fmax(collective_force - gravity + .32f * gravity, .32f * gravity));
}
inline float rotation_thrust(float hover, bool start, float upright, bool fade_inverted,
			     float collective_force = gravity)
{
	if (!std::isfinite(upright)) {
		return NAN;
	}

	float thrust = start ? boosted(hover, collective_force) : reduced(hover, collective_force);

	if (fade_inverted && upright < 0.f) {
		const float minimum = from_specific_force(hover, .32f * gravity);
		thrust += std::fmin(-upright, 1.f) * (minimum - thrust);
	}

	return thrust;
}

// Shared effective closed-loop braking calibration; no acceleration-arc inference.
inline float recovery_angle(float rate)
{
	if (!std::isfinite(rate) || rate <= 0.f) {
		return 4.71238898f;
	}

	constexpr float brake_acceleration = 5000.f * .01745329252f;
	const float lead = rate * rate / (2.f * brake_acceleration) + rate * .004f;
	return 6.283185307f - std::fmin(std::fmax(lead, .785398163f), 2.094395102f);
}

// First-half ascent only. No position optimizer or learned airframe coefficients.
inline float predict_peak(float speed, float hover, float rate, float accel_up, float thrust_max)
{
	if (!std::isfinite(speed) || !std::isfinite(hover) || !std::isfinite(rate)
	    || !std::isfinite(accel_up) || !std::isfinite(thrust_max)
	    || speed < 0.f || hover <= 0.f || hover >= thrust_max || rate <= 0.f || accel_up < 0.f) {
		return NAN;
	}

	constexpr float g = 9.80665f;
	constexpr float dt = .005f;
	// Existing profile response allowance; this is an assumption to validate,
	// not an identified motor/rotation time constant or a formal height bound.
	constexpr float response = .08f;
	constexpr float gain = dt / (response + dt);
	// Worst permitted launch tilt, opposite the selected rotation.
	float angle = -.174532925f;
	float omega = 0.f;
	float height = 0.f;
	float peak = 0.f;
	float thrust = std::fmin(from_specific_force(hover, g + accel_up), std::fmin(boosted(hover), thrust_max));

	for (int i = 0; i < 200; ++i) {
		const float upright = cosf(angle);
		const float command = rotation_thrust(hover, angle < .785398163f, upright, true);

		thrust += gain * (command - thrust);
		omega += gain * (rate - omega);
		angle += omega * dt;
		const float acceleration = g * (thrust * upright / hover - 1.f);
		height += speed * dt + .5f * acceleration * dt * dt;
		speed += acceleration * dt;
		peak = std::fmax(peak, height);

		if (speed <= 0.f) {
			return peak;
		}

		// A late apex would require modeling recovery: fail closed instead.
		if (angle >= 3.141592654f) {
			return NAN;
		}
	}

	return NAN;
}

struct PeakCache {
	bool valid{false};
	float speed{0.f}, hover{0.f}, rate{0.f}, accel{0.f}, maximum{0.f}, peak{NAN};

	float get(float new_speed, float new_hover, float new_rate, float new_accel, float new_maximum)
	{
		if (!std::isfinite(new_speed) || !std::isfinite(new_hover) || !std::isfinite(new_rate)
		    || !std::isfinite(new_accel) || !std::isfinite(new_maximum)) {
			return NAN;
		}

		// Round upward so speed changes within a cache bin cannot underpredict ascent.
		const float bounded_speed = std::ceil(new_speed / .02f) * .02f;

		if (!valid || std::fabs(bounded_speed - speed) > .001f || std::fabs(new_hover - hover) > .0001f || std::fabs(new_rate - rate) > .001f
		    || std::fabs(new_accel - accel) > .001f || std::fabs(new_maximum - maximum) > .0001f) {
			speed = bounded_speed;
			hover = new_hover;
			rate = new_rate;
			accel = new_accel;
			maximum = new_maximum;
			peak = predict_peak(speed, hover, rate, accel, maximum);
			valid = true;
		}

		return peak;
	}
};

}
