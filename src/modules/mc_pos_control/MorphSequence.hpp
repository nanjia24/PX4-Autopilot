#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <uORB/topics/morph_arm_setpoint.h>

// Angles are mechanical radians: 0 fully open, 1.05 folded.
class MorphSequence
{
public:
	static constexpr int Manual = 3;
	void capture() { _have_command = false; }
	using Output = morph_arm_setpoint_s;
	struct Input {
		uint64_t now, sample, range_sample;
		float left, right, range, vz, dt;
		bool feedback_valid, armed, landed, taking_off, landing, local_valid, attitude_ok;
		float z;
		uint8_t z_reset_counter;
	};

	struct Config {
		int mode;
		float bench, lift, preland, height, rate, final_rate;
		float end_range{-1.f};
		float manual_angle{NAN};
	};

	bool permit_takeoff{false};
	bool finalFold() const { return _phase == Output::PHASE_FINAL; }
	static constexpr uint64_t RangeFallbackUs = 750000;
	void resetRange()
	{
		_range_count = 0;
		_window_start = 0;
		_anchor_stamp = 0;
		_vertical_integral = 0.f;
		_integral_stamp = 0;
	}

	bool step(const Input &in, const Config &cfg, Output &out)
	{
		permit_takeoff = false;

		if (!in.landing || !in.armed || in.landed || cfg.mode != 2 || !(cfg.end_range > 0.f)) {
			resetRange();
		}

		if (cfg.mode == 0 || (cfg.mode == 1 && (in.armed || !in.landed))) {
			reset();
			return false;
		}

		const bool fresh = in.feedback_valid && in.sample > 0 && in.sample <= in.now && in.now - in.sample < 150000
				   && validAngle(in.left) && validAngle(in.right);

		if (!fresh || std::fabs(in.left - in.right) > 0.09f) {
			_climb_since = 0;
			_near_since = 0;
			_have_command = false;
			resetRange();
			return false; // backend holds its most recent incremental command
		}

		if (cfg.mode != _last_mode) {
			reset();
			_last_mode = cfg.mode;
		}

		if (!_have_command) {
			_reference[0] = clamp(in.left);
			_reference[1] = clamp(in.right);
			_hold[0] = _reference[0];
			_hold[1] = _reference[1];
			_have_command = true;
		}

		float goal = 0.f;
		bool hold_landing_pose = false;
		float rate = cfg.rate;

		// The land detector can clear during spool-up while the wheels still carry the load.
		// Keep part of the opening stroke until local velocity confirms sustained climb.
		const bool opening = in.taking_off && _phase == Output::PHASE_OPENING;
		const bool range_fresh = in.range_sample && in.range_sample <= in.now
					 && in.now - in.range_sample < 100000 && in.attitude_ok
					 && std::isfinite(in.range) && in.range > 0.f;

		if (!opening) {
			_opening_z = NAN;
			_opening_range = NAN;
		}

		if (in.taking_off && in.armed && in.local_valid && std::isfinite(in.z)
		    && (!std::isfinite(_opening_z) || _z_reset_counter != in.z_reset_counter)) {
			_opening_z = in.z;
			_opening_range = range_fresh ? in.range : NAN;
			_z_reset_counter = in.z_reset_counter;
		}

		// A transient vertical-estimator climb on the ground must not unfold the arms.
		// If takeoff began with a usable downward range, require independent clearance
		// confirmation too. An unavailable initial range retains the local-state gate.
		const bool clearance_confirmed = !std::isfinite(_opening_range)
						 || (range_fresh && in.range - _opening_range > 0.12f);
		const bool climbing = opening && !in.landed && in.local_valid && in.vz < -0.15f
				      && _opening_z - in.z > 0.12f && clearance_confirmed;

		if (!climbing) {
			_climb_since = 0;

		} else if (!_climb_since) {
			_climb_since = in.now;
		}

		const bool climb_confirmed = _climb_since && in.now - _climb_since >= 160000;

		if (cfg.mode == Manual) {
			_phase = Output::PHASE_HOLD;
			goal = cfg.manual_angle;

		} else if (cfg.mode == 1) {
			_phase = Output::PHASE_BENCH;
			goal = cfg.bench;

		} else if (!in.armed || (in.landed && !in.taking_off)) {
			_phase = Output::PHASE_GROUND;
			goal = 1.05f;

		} else if (in.taking_off && (in.landed || (opening && !climb_confirmed))) {
			_phase = Output::PHASE_OPENING;
			// A negative parameter explicitly denotes an uncalibrated flight envelope.
			const bool folded_takeoff = cfg.lift >= 1.05f;
			const bool calibrated = cfg.lift > 0.f && cfg.lift <= 1.05f;

			// Reserve part of the calibrated in-flight stroke even during a slow thrust ramp.
			if (folded_takeoff) {
				goal = 1.05f;

			} else {
				goal = calibrated && in.local_valid ? 0.5f * cfg.lift : std::max(in.left, in.right);
			}

			const bool angle_ready = folded_takeoff
						 ? std::fabs(in.left - goal) <= 0.035f && std::fabs(in.right - goal) <= 0.035f
						 : std::max(in.left, in.right) <= cfg.lift;
			permit_takeoff = calibrated && in.local_valid && in.attitude_ok
					 && angle_ready;

		} else if (in.landing && !in.landed) {
			const bool hold_until_near = std::fpclassify(cfg.preland) == FP_ZERO;

			const bool adaptive = cfg.end_range > 0.f;
			updateIntegral(in);
			float range = adaptive ? filteredRange(in) : in.range;
			const float stroke = std::max(0.f, 1.05f - std::min(in.left, in.right));
			float speed = adaptive ? closingSpeed(in, range) : in.vz;

			if (adaptive) {
				if (std::isfinite(range) && in.local_valid && in.attitude_ok && std::isfinite(in.vz)) {
					// Anchor to the median sample's time, not the newest frame's time.
					_anchor_range = range;
					_anchor_integral = _filtered_integral;
					_anchor_stamp = _filtered_stamp;
					range -= _vertical_integral - _filtered_integral;

				} else if (_phase == Output::PHASE_FINAL && _anchor_stamp && _anchor_stamp <= in.now
					   && in.now - _anchor_stamp < RangeFallbackUs && in.local_valid && in.attitude_ok
					   && std::isfinite(in.vz) && in.vz > 0.03f && in.vz <= 1.f) {
					// Only bridge short near-ground outages after the fold was already authorized.
					range = std::max(0.f, _anchor_range - (_vertical_integral - _anchor_integral));
					speed = in.vz;

				} else {
					_anchor_stamp = 0;
				}
			}

			const bool descending = std::isfinite(speed) && speed > 0.03f;
			const float distance_left = range - cfg.end_range;

			if (_phase != Output::PHASE_FINAL) {
				if (hold_until_near && _phase != Output::PHASE_PRELAND) {
					_landing_pose[0] = clamp(in.left);
					_landing_pose[1] = clamp(in.right);
					_reference[0] = _landing_pose[0];
					_reference[1] = _landing_pose[1];
				}

				_phase = Output::PHASE_PRELAND;
				const bool ready = hold_until_near || (cfg.preland > 0.f && cfg.preland < 1.05f &&
								       std::fabs(in.left - cfg.preland) < 0.03f && std::fabs(in.right - cfg.preland) < 0.03f);
				// Reserve 30% of the actuator speed for subsequent changes in descent rate.
				const float lead_time = stroke / (0.7f * cfg.final_rate) + 0.12f;
				const bool near = ready && (adaptive
							    ? descending && std::isfinite(range) && distance_left <= speed * lead_time
							    : in.local_valid && in.attitude_ok && in.vz >= 0.f && in.vz <= 0.5f &&
							    in.range_sample && in.range_sample <= in.now && in.now - in.range_sample < 100000 &&
							    in.range > 0.f && in.range <= cfg.height);

				if (!near) {
					_near_since = 0;

				} else if (!_near_since) {
					_near_since = in.range_sample;

				} else if (in.range_sample >= _near_since + 120000) {
					_phase = Output::PHASE_FINAL;
				}
			}

			hold_landing_pose = hold_until_near && _phase == Output::PHASE_PRELAND;
			goal = _phase == Output::PHASE_FINAL ? 1.05f : clamp(cfg.preland);

			if (_phase == Output::PHASE_FINAL) {
				rate = cfg.final_rate;

				if (adaptive) {
					// Match remaining angular travel to remaining descent time.
					rate = descending && std::isfinite(range)
					       ? std::min(rate, stroke * speed / std::max(0.005f, distance_left)) : 0.f;
				}
			}

		} else {
			_phase = Output::PHASE_FLIGHT;
		}

		if (_phase != Output::PHASE_PRELAND) {
			_near_since = 0;
		}

		// Allow 150 ms of rate-dependent tracking lag, capped at 0.12 rad even for a stalled servo.
		const float follow_window = std::max(0.08f, std::min(0.12f, rate * 0.15f));
		const float measured[2] = {in.left, in.right};
		const float step_size = rate * std::max(0.f, std::min(in.dt, 0.04f));

		for (int i = 0; i < 2; ++i) {
			const float delta = std::max(-step_size, std::min(step_size,
						     (hold_landing_pose ? _landing_pose[i] : (std::isfinite(goal) ? goal : _hold[i])) - _reference[i]));
			const float bounded = clamp(std::max(measured[i] - follow_window, std::min(measured[i] + follow_window, _reference[i] + delta)));
			_reference[i] += std::max(-step_size, std::min(step_size, bounded - _reference[i]));
			out.angle[i] = _reference[i];
		}

		out.timestamp = in.now;
		out.rate_limit = rate;
		out.phase = _phase;
		return true;
	}

private:
	void updateIntegral(const Input &in)
	{
		if (!in.local_valid || !in.attitude_ok || !std::isfinite(in.vz)) {
			resetRange();
			return;
		}

		if (_integral_stamp && in.now > _integral_stamp && in.now - _integral_stamp < 100000
		    && _range_reset_counter == in.z_reset_counter) {
			_vertical_integral += 0.5f * (_integral_vz + in.vz) * (in.now - _integral_stamp) * 1e-6f;

		} else {
			resetRange();
		}

		_range_reset_counter = in.z_reset_counter;
		_integral_stamp = in.now;
		_integral_vz = in.vz;
	}

	// Use distinct samples so one short return cannot command full speed.
	float filteredRange(const Input &in)
	{
		if (!in.range_sample || in.range_sample > in.now || in.now - in.range_sample >= 100000
		    || !std::isfinite(in.range) || in.range <= 0.f) {
			_range_count = 0;
			return NAN;
		}

		if (_range_count && (in.range_sample < _range_stamp || in.range_sample - _range_stamp >= 100000)) {
			_range_count = 0;
		}

		if (!_range_count || in.range_sample != _range_stamp) {
			_ranges[0] = _ranges[1];
			_ranges[1] = _ranges[2];
			_ranges[2] = {in.range, _vertical_integral - in.vz *(in.now - in.range_sample) * 1e-6f, in.range_sample};
			_range_count = std::min(3, _range_count + 1);
			_range_stamp = in.range_sample;
		}

		if (_range_count != 3) { return NAN; }

		RangeSample samples[3] {_ranges[0], _ranges[1], _ranges[2]};
		std::sort(samples, samples + 3, [](const RangeSample & a, const RangeSample & b) { return a.range < b.range; });
		_filtered_stamp = samples[1].stamp;
		_filtered_integral = samples[1].integral;
		return samples[1].range;
	}

	// Correct slow local-velocity errors from the observed closure over the same
	// interval. Keep the immediate response to acceleration from local velocity.
	float closingSpeed(const Input &in, float range)
	{
		if (!in.local_valid || !in.attitude_ok || !std::isfinite(in.vz) || !std::isfinite(range)) {
			_window_start = 0;
			return NAN;
		}

		if (!_window_start || _filtered_stamp < _speed_stamp || _filtered_stamp - _speed_stamp >= 100000) {
			_window_start = _speed_stamp = _filtered_stamp;
			_window_range = range;
			_window_integral = _filtered_integral;
			_speed_correction = 0.f;

		} else if (_filtered_stamp > _speed_stamp) {
			_speed_stamp = _filtered_stamp;

			if (_speed_stamp - _window_start >= 160000) {
				const float duration = (_speed_stamp - _window_start) * 1e-6f;
				const float error = (_window_range - range - (_filtered_integral - _window_integral)) / duration;
				_speed_correction += 0.5f * (std::max(-0.2f, std::min(error, 0.2f)) - _speed_correction);
				_window_start = _speed_stamp;
				_window_range = range;
				_window_integral = _filtered_integral;
			}
		}

		return in.vz + _speed_correction;
	}

	uint64_t _window_start{0};
	uint64_t _speed_stamp{0};
	float _window_range{0.f};
	float _window_integral{0.f};
	float _speed_correction{0.f};
	float _vertical_integral{0.f};
	float _integral_vz{0.f};
	uint64_t _integral_stamp{0};
	uint8_t _range_reset_counter{0};
	float _filtered_integral{0.f};
	uint64_t _filtered_stamp{0};
	float _anchor_range{0.f};
	float _anchor_integral{0.f};
	uint64_t _anchor_stamp{0};

	struct RangeSample {
		float range;
		float integral;
		uint64_t stamp;
	};
	RangeSample _ranges[3] {};
	int _range_count{0};
	uint64_t _range_stamp{0};
	static float clamp(float value) { return std::max(0.f, std::min(value, 1.05f)); }
	static bool validAngle(float value) { return std::isfinite(value) && value >= -0.03f && value <= 1.08f; }
	void reset() { resetRange(); _climb_since = 0; _have_command = false; _near_since = 0; _phase = Output::PHASE_GROUND; }
	int _last_mode{-1};
	float _hold[2] {};
	bool _have_command{false};
	uint8_t _phase{Output::PHASE_GROUND};
	uint64_t _near_since{0};
	uint64_t _climb_since{0};
	float _opening_z{NAN};
	float _opening_range{NAN};
	uint8_t _z_reset_counter{0};
	float _reference[2] {};
	float _landing_pose[2] {};
};
