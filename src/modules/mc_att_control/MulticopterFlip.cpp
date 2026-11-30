/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include "mc_att_control.hpp"
#include <lib/geo/geo.h>
#include "FlipHeightPrediction.hpp"

using matrix::Eulerf;
using matrix::AxisAnglef;
using matrix::Quatf;
using matrix::Vector3f;

void
MulticopterAttitudeControl::run_mc_flip(const vehicle_attitude_s &attitude)
{
	mc_flip_control_s control{};

	if (!_flip_control_sub.copy(&control) || control.started == 0) {
		return;
	}

	const Quatf q{attitude.q};

	if (!q.isAllFinite() || fabsf(q.norm() - 1.f) > .02f) {
		return;
	}

	using Status = mc_flip_status_s;
	const hrt_abstime now = hrt_absolute_time();
	const unsigned axis = control.axis;
	const float direction = control.direction;
	const bool aim_endpoint = control.endpoint;
	Vector3f body_axis{};
	body_axis(axis) = 1.f;

	if (_flip_status.started != control.started) {
		_flip_height_budget = 0.f;
		_flip_peak_cache = {};

		if (control.terminal_return) {
			const float budget = _param_flip_height_budget.get();
			_flip_height_budget = budget > 0.f ? math::min(budget, .60f) : .60f;
		}

		_flip_status = {};
		_flip_status.started = control.started;
		_flip_status.state = aim_endpoint ? Status::STATE_PREPARE : Status::STATE_START;
		_flip_status.axis = control.axis;
		_flip_status.direction = control.direction;
		_flip_recovery_attitude = q;
		_flip_previous_attitude = q;
		_flip_axis_world = q.rotateVector(body_axis);
		_flip_rotation_deadline = control.deadline;
		_flip_recovery_started = 0;
		_flip_settled_since = 0;
		_flip_recovery_continue_rotation = false;
		_flip_aborted_preparation = false;
		const bool altitude_controlled = control.entry_mode == vehicle_status_s::NAVIGATION_STATE_ALTCTL
						 || control.entry_mode == vehicle_status_s::NAVIGATION_STATE_POSCTL;
		_flip_throttle_enabled = !altitude_controlled || fabsf(control.throttle_stick) <= _param_man_deadzone.get();
		_flip_throttle_stick = _flip_throttle_enabled ? control.throttle_stick : 0.f;

		if (aim_endpoint) {
			_flip_launch_speed = axis == 0 ? _param_flip_roll_vz.get() : _param_flip_pitch_vz.get();
			_flip_hover_thrust = _param_mpc_thr_hover.get();
			_flip_hover_valid = !_param_mpc_use_hte.get();

			if (_param_mpc_use_hte.get()) {
				hover_thrust_estimate_s estimate{};
				_flip_hover_valid = _hover_thrust_estimate_sub.copy(&estimate) && estimate.valid && estimate.timestamp
						    && now < estimate.timestamp + 100_ms && PX4_ISFINITE(estimate.hover_thrust)
						    && estimate.hover_thrust >= .05f && estimate.hover_thrust <= .9f;

				if (_flip_hover_valid) {
					_flip_hover_thrust = estimate.hover_thrust;
				}
			}

			_flip_hover_valid &= PX4_ISFINITE(_flip_hover_thrust) && _flip_hover_thrust >= .05f
					     && _flip_hover_thrust <= .9f;
		}

		_flip_attitude_reset_counter = attitude.quat_reset_counter;
		_man_roll_input_filter.reset(0.f);
		_man_pitch_input_filter.reset(0.f);
		_yaw_setpoint_stabilized = NAN;
		_stick_yaw.reset(Eulerf(q).psi(), _unaided_heading);

		if (aim_endpoint) {
			_flip_recovery_attitude = Quatf(Eulerf(0.f, 0.f, Eulerf(q).psi()));
		}
	}

	const bool estimator_reset = _flip_attitude_reset_counter != attitude.quat_reset_counter;

	if (estimator_reset) {
		const Quatf delta_reset(attitude.delta_q_reset);

		if (!delta_reset.isAllFinite() || fabsf(delta_reset.norm() - 1.f) > .02f) {
			return;
		}

		_flip_recovery_attitude = delta_reset * _flip_recovery_attitude;
		_flip_previous_attitude = q;
		_flip_axis_world = delta_reset.rotateVector(_flip_axis_world);
		_flip_attitude_reset_counter = attitude.quat_reset_counter;
		_quat_reset_counter = attitude.quat_reset_counter;
	}

	// Use the short body-frame quaternion increment. Euler angles wrap on rolls
	// and exchange roll and yaw branches when pitching through 90 degrees.
	const Quatf delta = (_flip_previous_attitude.inversed() * q).canonical();
	_flip_status.rotation_rad += direction * 2.f * atan2f(delta(axis + 1), delta(0));
	_flip_previous_attitude = q;

	const bool axis_aligned = q.rotateVector(body_axis).dot(_flip_axis_world) > cosf(math::radians(35.f));
	const float upright = math::constrain(q.dcm_z()(2), -1.f, 1.f);
	const float rotation = _flip_status.rotation_rad;

	const float recovery_angle = aim_endpoint ? flip_height::recovery_angle(control.rate_rad_s) :
				     math::radians(axis == 0 ? 270.f : 315.f);
	uint8_t &state = _flip_status.state;
	uint8_t &reason = _flip_status.reason;
	const bool preparing = state == Status::STATE_PREPARE;
	vehicle_local_position_s launch_position{};
	const float launch_alignment = cosf(math::radians(10.f));

	// Enter the terminal arc only after the body can track a small tilt.
	// At 200 deg/s and the observed 4900 deg/s^2 braking rate, stop angle is ~4 deg.
	if (control.terminal_return && state == Status::STATE_RECOVER && upright >= cosf(math::radians(25.f))) {
		vehicle_angular_velocity_s gyro{};

		if (_flip_angular_velocity_sub.copy(&gyro) && gyro.timestamp && now < gyro.timestamp + 100_ms
		    && Vector3f(gyro.xyz).norm() <= math::radians(200.f) && now < _flip_rotation_deadline) {
			state = Status::STATE_RETURN;
			_flip_rotation_deadline = now + mc_flip_control_s::RETURN_TIMEOUT_US;
		}
	}

	// A climb stick held through selection becomes live again after passing through neutral.
	if (_manual_control_setpoint.valid && PX4_ISFINITE(_manual_control_setpoint.throttle)) {
		_flip_throttle_enabled |= fabsf(_manual_control_setpoint.throttle) <= _param_man_deadzone.get();
		_flip_throttle_stick = _flip_throttle_enabled ? _manual_control_setpoint.throttle : 0.f;
	}

	vehicle_local_position_s terminal_position{};

	if (state < Status::STATE_ABANDON || state == Status::STATE_RETURN) {
		uint8_t abort_reason = control.abort_reason;

		if (estimator_reset) {
			abort_reason = Status::REASON_ESTIMATOR;

		} else if (abort_reason == Status::REASON_NONE && now >= (preparing ?
				control.started + mc_flip_control_s::POP_UP_TIMEOUT_US : _flip_rotation_deadline)) {
			abort_reason = Status::REASON_TIMEOUT;

		} else if (state == Status::STATE_RETURN && abort_reason == Status::REASON_NONE) {
			if (!_vehicle_local_position_sub.copy(&terminal_position) || !terminal_position.timestamp
			    || now >= terminal_position.timestamp + 100_ms || !terminal_position.xy_valid || !terminal_position.z_valid
			    || !terminal_position.v_xy_valid || !terminal_position.v_z_valid
			    || terminal_position.xy_reset_counter != control.xy_reset_counter
			    || terminal_position.z_reset_counter != control.z_reset_counter
			    || !Vector3f(control.entry_position).isAllFinite()
			    || !Vector3f(terminal_position.x, terminal_position.y, terminal_position.z).isAllFinite()
			    || !Vector3f(terminal_position.vx, terminal_position.vy, terminal_position.vz).isAllFinite()) {
				abort_reason = Status::REASON_ESTIMATOR;

			} else if (fabsf(_flip_throttle_stick) > _param_man_deadzone.get()) {
				abort_reason = Status::REASON_STICK;
			}

		} else if (preparing && abort_reason == Status::REASON_NONE) {
			if (!_flip_hover_valid) {
				PX4_WARN("Flip: hover thrust estimate unavailable");
				abort_reason = Status::REASON_ESTIMATOR;

			} else if (!PX4_ISFINITE(_flip_launch_speed) || _flip_launch_speed <= 0.f) {
				PX4_WARN("Flip: invalid launch calibration for %s", axis == 0 ? "roll" : "pitch");
				abort_reason = Status::REASON_ALTITUDE;

			} else if (!_vehicle_local_position_sub.copy(&launch_position) || !launch_position.v_z_valid
				   || !PX4_ISFINITE(launch_position.vz) || launch_position.timestamp == 0
				   || now >= launch_position.timestamp + 100_ms) {
				abort_reason = Status::REASON_ALTITUDE;

			} else if (fabsf(_flip_throttle_stick) > _param_man_deadzone.get()) {
				abort_reason = Status::REASON_STICK;

			} else if (_flip_height_budget > 0.f) {
				if (!launch_position.z_valid || !PX4_ISFINITE(launch_position.z)
				    || !PX4_ISFINITE(control.entry_position[2]) || launch_position.z_reset_counter != control.z_reset_counter) {
					abort_reason = Status::REASON_ALTITUDE;

				} else if (fabsf(math::degrees(control.rate_rad_s) - 900.f) > 1.f) {
					// Retain the currently validated rate envelope.
					abort_reason = Status::REASON_TRACKING;

				} else {
					const float rise = control.entry_position[2] - launch_position.z;
					// Predict ascent using the existing first-half thrust schedule.
					const float speed = math::max(_flip_launch_speed, -launch_position.vz);
					const float peak = _flip_peak_cache.get(speed, _flip_hover_thrust,
										control.rate_rad_s, _param_mpc_acc_up_max.get(), _param_mpc_thr_max.get());

					if (!PX4_ISFINITE(peak) || rise + peak + .06f > _flip_height_budget) {
						abort_reason = Status::REASON_ALTITUDE;
					}
				}
			}

		} else if (abort_reason == Status::REASON_NONE && state < Status::STATE_RECOVER && !axis_aligned) {
			abort_reason = Status::REASON_TRACKING;
		}

		if (abort_reason != Status::REASON_NONE) {
			_flip_aborted_preparation = preparing;
			// A reversal near inversion can cost more time and thrust than continuing
			// the same body-axis rotation until the upright attitude is reachable.
			_flip_recovery_continue_rotation = !preparing && state < Status::STATE_RECOVER && axis_aligned && upright < 0.f
							   && rotation >= M_PI_2_F && rotation < recovery_angle
							   && abort_reason != Status::REASON_ESTIMATOR;
			state = Status::STATE_ABANDON;
			reason = abort_reason;
			_flip_recovery_started = now;
			_flip_settled_since = 0;
			_flip_recovery_attitude = Quatf(Eulerf(0.f, 0.f, Eulerf(_flip_recovery_attitude).psi()));
		}
	}

	switch (state) {
	case Status::STATE_PREPARE:
		if (upright >= launch_alignment && launch_position.vz <= -_flip_launch_speed) {
			_flip_status.rotation_rad = 0.f;
			_flip_axis_world = q.rotateVector(body_axis);
			_flip_rotation_deadline = now + control.deadline - control.started - mc_flip_control_s::POP_UP_TIMEOUT_US;
			state = Status::STATE_START;
		}

		break;

	case Status::STATE_START:
		if (rotation >= math::radians(45.f)) {
			state = axis == 0 ? Status::STATE_ROLL : Status::STATE_PITCH_A;
		}

		break;

	case Status::STATE_ROLL:
		if (rotation >= recovery_angle) {
			state = Status::STATE_RECOVER;
		}

		break;

	case Status::STATE_PITCH_A:
		if (rotation >= M_PI_2_F) {
			state = Status::STATE_PITCH_B;
		}

		break;

	case Status::STATE_PITCH_B:
		if (rotation >= recovery_angle) {
			state = Status::STATE_RECOVER;
		}

		break;
	}


	// Keep the accepted hover reference through the short maneuver. Invalid HTE updates
	// must not switch the Flip's thrust schedule back to an unrelated configured value.
	const float hover_thrust = aim_endpoint ? _flip_hover_thrust : _hover_thrust_slew_rate.getState();
	const float base_thrust = control.entry_mode == vehicle_status_s::NAVIGATION_STATE_ACRO ?
				  math::constrain((_flip_throttle_stick + 1.f) * .5f, 0.f, 1.f) :
				  (aim_endpoint && fabsf(_flip_throttle_stick) <= _param_man_deadzone.get() ?
				   hover_thrust : throttle_curve(_flip_throttle_stick));

	if (_flip_recovery_continue_rotation && (!axis_aligned || rotation >= recovery_angle
			|| now >= _flip_recovery_started + 650_ms)) {
		_flip_recovery_continue_rotation = false;
	}

	const bool rotating = (state > Status::STATE_PREPARE && state < Status::STATE_RECOVER)
			      || _flip_recovery_continue_rotation;
	const float baseline = reason == Status::REASON_NONE ? base_thrust : hover_thrust;
	const bool boost = state == Status::STATE_START || (!rotating && upright > .5f);
	const float collective_force = CONSTANTS_ONE_G * (baseline / hover_thrust);
	const float boosted_thrust = flip_height::boosted(hover_thrust, collective_force);
	const float reduced_thrust = flip_height::reduced(hover_thrust, collective_force);
	float descent_target = NAN;
	float thrust = rotating ? flip_height::rotation_thrust(hover_thrust, state == Status::STATE_START, upright,
			(control.entry_mode == vehicle_status_s::NAVIGATION_STATE_ALTCTL
			 || control.entry_mode == vehicle_status_s::NAVIGATION_STATE_POSCTL) && reason == Status::REASON_NONE, collective_force) :
		       (boost ? boosted_thrust : reduced_thrust);

	if (state == Status::STATE_PREPARE) {
		const float accel_up = upright >= launch_alignment ? _param_mpc_acc_up_max.get() : 0.f;
		thrust = math::min(flip_height::from_specific_force(hover_thrust, CONSTANTS_ONE_G + accel_up),
				   math::min(boosted_thrust, _param_mpc_thr_max.get()));

	} else if ((control.entry_mode == vehicle_status_s::NAVIGATION_STATE_ALTCTL
		    || control.entry_mode == vehicle_status_s::NAVIGATION_STATE_POSCTL) && reason == Status::REASON_NONE) {
		if (rotation > M_PI_F && upright > 0.f && fabsf(_flip_throttle_stick) <= _param_man_deadzone.get()) {
			vehicle_local_position_s position{};

			if (_vehicle_local_position_sub.copy(&position) && position.v_z_valid && PX4_ISFINITE(position.vz)
			    && position.timestamp != 0 && now < position.timestamp + 100_ms) {
				// Start braking as soon as thrust points upward on the return arc.
				// Keep the original boost ceiling for differential motor authority.
				const float accel_up = math::constrain(position.vz * _param_mpc_z_vel_p_acc.get(), 0.f,
								       _param_mpc_acc_up_max.get());
				const float brake_thrust = flip_height::from_specific_force(hover_thrust, CONSTANTS_ONE_G + accel_up);
				const float ceiling = math::min(boosted_thrust, _param_mpc_thr_max.get());
				const float blend = math::min(upright / .5f, 1.f);
				thrust = reduced_thrust + blend * (math::min(brake_thrust, ceiling) - reduced_thrust);

				if (aim_endpoint && upright > .45f && position.z_valid && PX4_ISFINITE(position.z)
				    && position.z_reset_counter == control.z_reset_counter && PX4_ISFINITE(control.entry_position[2])) {
					const float height_remaining = control.entry_position[2] - position.z;
					const float down_speed = math::max(position.vz, 0.f);
					// Brake the downward motion over the remaining height, allowing for motor response.
					// In the FPV5 return arc, the estimated height led truth by about
					// 40 ms of descent; the stressed motor model adds another 40 ms.
					const float response_time = (_flip_height_budget > 0.f) ? .08f : .025f;
					const float distance = math::max(height_remaining - down_speed * response_time, .05f);
					const float accel = down_speed * down_speed / (2.f * distance);
					const float accel_limited = math::min(accel, 2.f * _param_mpc_acc_up_max.get());
					const float target = flip_height::from_specific_force(hover_thrust, CONSTANTS_ONE_G + accel_limited) / upright;
					thrust = math::constrain(target, reduced_thrust, ceiling);

					if (_flip_height_budget > 0.f && state == Status::STATE_RECOVER
					    && upright > cosf(math::radians(25.f))) {
						// Use the existing vertical velocity gain on either axis. The remaining
						// height supplies a minimum braking demand without forecasting attitude timing.
						const float stop_accel = math::constrain(down_speed * _param_mpc_z_vel_p_acc.get(),
									 0.f, 2.f * _param_mpc_acc_up_max.get());
						const float demand = flip_height::from_specific_force(hover_thrust, CONSTANTS_ONE_G + stop_accel) / upright;
						descent_target = math::constrain(math::max(target, demand), reduced_thrust, _param_mpc_thr_max.get());
					}
				}
			}
		}
	}

	if (PX4_ISFINITE(descent_target)) {
		thrust = descent_target;
	}

	// A refused/cancelled entry has not rotated. Do not apply the airborne
	// recovery boost: it adds climb momentum exactly when entry was rejected.
	if (_flip_aborted_preparation && state == Status::STATE_ABANDON) {
		vehicle_local_position_s entry_exit{};
		thrust = hover_thrust;

		if (_vehicle_local_position_sub.copy(&entry_exit) && entry_exit.v_z_valid && entry_exit.timestamp
		    && now < entry_exit.timestamp + 100_ms && PX4_ISFINITE(entry_exit.vz) && upright > .5f) {
			const float acceleration = math::constrain(entry_exit.vz * _param_mpc_z_vel_p_acc.get(),
						   -_param_mpc_acc_up_max.get(), _param_mpc_acc_up_max.get());
			thrust = math::constrain(hover_thrust * (1.f + acceleration / CONSTANTS_ONE_G) / upright,
						 .12f, _param_mpc_thr_max.get());
		}
	}

	Vector3f rates{};

	if (rotating) {
		rates = body_axis * (direction * control.rate_rad_s);

	} else {
		Quatf attitude_target = _flip_recovery_attitude;

		if (aim_endpoint && state == Status::STATE_PREPARE && launch_position.xy_valid && launch_position.v_xy_valid
		    && launch_position.xy_reset_counter == control.xy_reset_counter) {
			const Vector3f displacement{launch_position.x - control.entry_position[0],
						    launch_position.y - control.entry_position[1], 0.f};
			const Vector3f velocity{launch_position.vx, launch_position.vy, 0.f};

			if (displacement.isAllFinite() && velocity.isAllFinite()) {
				const Vector3f along_flip = _flip_recovery_attitude.rotateVector(body_axis.cross(Vector3f{0.f, 0.f, -direction}));
				// Symmetric displacement feed-forward calibrated from the zero-bias rotation ledger.
				// Position/velocity feedback and the existing tilt limit remain active.
				const float coast_time = 1.45f * 2.f * M_PI_F / math::max(control.rate_rad_s, 1.f);
				constexpr float rotation_displacement = .16f;
				const float expected_error = (displacement + coast_time * velocity).dot(along_flip) + rotation_displacement;
				const float tilt = math::constrain(-math::radians(65.f) * expected_error,
								   -math::radians(10.f), math::radians(10.f));
				attitude_target = attitude_target * Quatf(AxisAnglef(body_axis * (direction * tilt)));
			}
		}

		if (state == Status::STATE_RETURN) {
			const Vector3f error = Vector3f(control.entry_position)
					       - Vector3f(terminal_position.x, terminal_position.y, terminal_position.z);
			const Vector3f velocity{terminal_position.vx, terminal_position.vy, terminal_position.vz};
			// Critically damped vertical dynamics, natural frequency 2.5 rad/s.
			const float vertical_accel = 6.25f * error(2) - 5.f * velocity(2);
			const float up = CONSTANTS_ONE_G - math::constrain(vertical_accel, -2.f * _param_mpc_acc_up_max.get(),
					 _param_mpc_acc_up_max.get());
			// Include the measured attitude in horizontal braking. The initial
			// trials give a 0.22 s tilt time constant. For tau*a' + a = u,
			// place poles at -1/tau and a double pole at -omega.
			constexpr float tau = .22f;
			constexpr float omega = 3.f;
			const matrix::Vector2f actual_accel = matrix::Vector2f(q.dcm_z().xy()) * (-up / math::max(upright, .5f));
			matrix::Vector2f horizontal = sq(omega) * matrix::Vector2f(error.xy())
						      - (2.f * omega + tau * sq(omega)) * matrix::Vector2f(velocity.xy())
						      - 2.f * tau * omega * actual_accel;
			const float tilt_limit = up * tanf(math::radians(15.f));
			horizontal *= tilt_limit / math::max(tilt_limit, horizontal.norm());
			const Vector3f body_z{-horizontal(0), -horizontal(1), up};
			attitude_target = Quatf(Vector3f(0.f, 0.f, 1.f), body_z.normalized()) * _flip_recovery_attitude;
			thrust = math::constrain(hover_thrust * up / (CONSTANTS_ONE_G * math::max(upright, .5f)),
						 .12f, _param_mpc_thr_max.get());

			if (error.xy().norm() <= .12f && fabsf(error(2)) <= .10f
			    && velocity.xy().norm() <= .20f && fabsf(velocity(2)) <= .20f
			    && upright >= cosf(math::radians(5.f))) {
				state = Status::STATE_FINISHED;
			}
		}

		_attitude_control.setAttitudeSetpoint(attitude_target, 0.f);
		rates = _attitude_control.update(q);

		if (state == Status::STATE_RECOVER) {
			const Eulerf current_attitude{q};
			const Eulerf entry_attitude{_flip_recovery_attitude};
			const float axis_error = matrix::wrap_pi(current_attitude(axis) - entry_attitude(axis));

			const float gate = math::radians(5.f);

			if (!control.terminal_return && fabsf(axis_error) <= gate) {
				state = Status::STATE_FINISHED;
			}

		} else if (state == Status::STATE_ABANDON) {
			vehicle_angular_velocity_s angular_velocity{};
			const bool gyro_ok = _flip_angular_velocity_sub.copy(&angular_velocity) && angular_velocity.timestamp != 0
					     && now < angular_velocity.timestamp + 100_ms;
			const Vector3f measured_rates(angular_velocity.xyz);
			const bool settled = gyro_ok && upright >= cosf(math::radians(5.f))
					     && measured_rates.xy().norm() <= math::radians(35.f)
					     && fabsf(measured_rates(2)) < math::radians(120.f);

			if (settled) {
				if (_flip_settled_since == 0) {
					_flip_settled_since = now;
				}

				if (now >= _flip_settled_since + 60_ms) {
					state = Status::STATE_FINISHED;
				}

			} else {
				_flip_settled_since = 0;
			}

			if (state == Status::STATE_ABANDON && now >= _flip_recovery_started + 1350_ms) {
				state = Status::STATE_RECOVERY_FAILED;
			}
		}
	}

	_thrust_setpoint_body = Vector3f(0.f, 0.f, -thrust);
	publish_rates_setpoint(rates, now, _flip_rates_setpoint_pub);
	_last_attitude_setpoint = now;

	_flip_status.timestamp = now;
	_flip_status.thrust = thrust;
	_flip_status.terminal_return = control.terminal_return;
	_flip_status.expected_tilt = upright < cosf(math::radians(30.f))
				     && ((rotating && axis_aligned && rotation >= math::radians(30.f))
					 || state == Status::STATE_RECOVER
					 || (state == Status::STATE_ABANDON && reason != Status::REASON_TRACKING));
	_flip_status_pub.publish(_flip_status);
}
