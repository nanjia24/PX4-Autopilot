// Exercise the production state machine with virtual timestamps and measured joint inputs.
#include <px4_platform_common/defines.h>
#include <visibility.h>
#include <modules/mc_pos_control/MorphSequence.hpp>
#include <lib/morph/MorphArmState.hpp>
#include <cassert>
#include <cstdio>

static void reviewRegression()
{
	using Out = MorphSequence::Output;
	MorphSequence::Config cfg{2, 0.f, 1.05f, 0.f, -1.f, 0.5f, 0.74f, 0.145f};
	MorphSequence::Input in{1000000, 1000000, 1000000, 0.f, 0.f, 0.5f, 0.25f, 0.02f,
				true, true, false, false, true, true, true, -1.f, 0};
	Out out{};
	MorphSequence seq;
	auto tick = [&](bool range_valid = true) {
		in.now += 20000;
		in.sample = in.now;
		in.range_sample = range_valid ? in.now : 0;
		in.range = range_valid ? in.range - in.vz * in.dt : NAN;
		assert(seq.step(in, cfg, out));
	};

	for (int i = 0; i < 12; ++i) { tick(); }

	assert(out.phase == Out::PHASE_FINAL);

	// Use the production attitude predicate and projected slant range at 12-18 degrees.
	for (int angle : {12, 15, 18}) {
		const float tilt_cos = std::cos(angle * 3.14159265f / 180.f);
		in.attitude_ok = morph::attitudeOk(tilt_cos);
		const float vertical_range = in.range;
		in.range = (vertical_range / tilt_cos) * tilt_cos;
		tick();
		assert(out.rate_limit > 0.f && out.angle[0] > in.left);
		in.left = in.right = out.angle[0];
	}
	assert(!morph::attitudeOk(std::cos(30.f * 3.14159265f / 180.f)));

	// Invalid/absent range cannot initiate a fold, but a bounded outage can finish it.
	for (int i = 0; i < 15; ++i) {
		const float previous = out.angle[0];
		tick(false);
		assert(out.rate_limit > 0.f && out.angle[0] > previous);
		in.left = in.right = out.angle[0];
	}

	for (int i = 0; i < 25; ++i) { tick(false); }

	assert(out.rate_limit == 0.f);
	const float held = out.angle[0];

	for (int i = 0; i < 50; ++i) { tick(false); assert(out.angle[0] == held); }

	// Fresh range must re-establish a complete median window before resuming.
	in.range = 0.18f;
	tick(); assert(out.rate_limit == 0.f);
	tick(); assert(out.rate_limit == 0.f);
	tick(); assert(out.rate_limit > 0.f);
	in.vz = -0.1f;
	tick(false); assert(out.rate_limit == 0.f);
	in.vz = 0.2f;
	tick(false); assert(out.rate_limit == 0.f); // invalidated anchor cannot restart
	in.range = 0.18f;

	for (int i = 0; i < 3; ++i) { tick(); }

	in.local_valid = false;
	tick(false); assert(out.rate_limit == 0.f);
	in.local_valid = true;
	in.range = 0.18f;

	for (int i = 0; i < 3; ++i) { tick(); }

	++in.z_reset_counter;
	tick(false); assert(out.rate_limit == 0.f);
	in.range = 0.18f;

	for (int i = 0; i < 3; ++i) { tick(); }

	in.attitude_ok = false;
	tick(false); assert(out.rate_limit == 0.f);
	in.attitude_ok = true;
	seq = MorphSequence{};
	in.left = in.right = 0.f;

	for (int i = 0; i < 60; ++i) { tick(false); assert(out.phase == Out::PHASE_PRELAND); }

	// The median's own timestamp/integral removes acceleration-induced closure bias.
	seq = MorphSequence{};
	in.range = 0.45f;
	in.vz = 0.15f;
	float range = in.range;

	for (int i = 0; i < 120; ++i) {
		const float previous_vz = in.vz;
		in.vz = 0.15f + 0.08f * std::sin(i * 0.2f);
		range -= 0.5f * (previous_vz + in.vz) * in.dt;
		in.now += 20000; in.sample = in.range_sample = in.now; in.range = range;
		assert(seq.step(in, cfg, out));

		if (out.phase == Out::PHASE_FINAL && range > cfg.end_range + 0.04f) {
			const float expected = std::min(cfg.final_rate, 1.05f * in.vz / (range - cfg.end_range));
			assert(std::fabs(out.rate_limit - expected) < 0.015f);
		}
	}

	// Full configured fold rate remains trackable with 120 ms actuator lag; a stall stays bounded.
	seq = MorphSequence{};
	in.range = 0.55f; in.vz = 0.2f; cfg.end_range = 0.5f;
	float delayed[6] {};

	for (int i = 0; i < 100; ++i) {
		in.now += 20000; in.sample = in.range_sample = in.now;
		in.left = in.right = delayed[i % 6];
		in.range -= in.vz * in.dt;
		const float previous_target = out.angle[0];
		assert(seq.step(in, cfg, out));

		if (i > 20 && out.angle[0] < 0.95f) {
			assert(std::fabs(out.rate_limit - cfg.final_rate) < 1e-5f);
			assert(std::fabs(out.angle[0] - previous_target - cfg.final_rate * in.dt) < 1e-5f);
		}

		delayed[i % 6] = out.angle[0];
	}

	assert(out.angle[0] > 1.015f);
	seq = MorphSequence{};
	in.left = in.right = 0.f; in.range = 0.55f;

	for (int i = 0; i < 100; ++i) {
		in.now += 20000; in.sample = in.range_sample = in.now;
		in.range -= in.vz * in.dt;
		assert(seq.step(in, cfg, out)); assert(out.angle[0] <= 0.12001f);
	}

	// Confirmed opening survives the authorized normal Hold transition and completes.
	seq = MorphSequence{};
	in.left = in.right = 1.05f; in.landing = false; in.taking_off = true;
	in.landed = true; in.vz = 0.f; in.z = 0.f;
	tick();
	in.landed = false; in.vz = -0.3f; in.z = -0.2f;

	for (int i = 0; i < 12; ++i) { tick(); }

	assert(out.phase == Out::PHASE_FLIGHT);
	morph_operation_s op{};
	op.timestamp = in.now - 200000;
	op.action = morph_operation_s::TAKEOFF;
	assert(morph::openingConfirmed(out, op.timestamp, in.now));
	assert(!morph::takeoffActive(op, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER, false));
	op.takeoff_hold = true;
	in.vz = 0.f;

	for (int i = 0; i < 130; ++i) {
		in.taking_off = morph::takeoffActive(op, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER, false);
		tick(); in.left = in.right = out.angle[0];
	}

	assert(out.angle[0] == 0.f);
	morph_arm_feedback_s fb{};
	fb.valid_mask = 3; fb.timestamp_sample = in.now;
	fb.angle[0] = fb.angle[1] = 0.035f;
	assert(morph::at(fb, in.now, 0.f));
	assert(morph::takeoffComplete(fb, out, op, in.now, false));
	assert(!morph::takeoffComplete(fb, out, op, in.now, true));
	assert(!morph::takeoffComplete(fb, out, op, in.now + 150000, false));
	fb.angle[1] = 0.0351f; assert(!morph::at(fb, in.now, 0.f));
	assert(!morph::takeoffActive(op, vehicle_status_s::NAVIGATION_STATE_POSCTL, false));
	assert(!morph::takeoffActive(op, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER, true));
	op.action = morph_operation_s::MANUAL;
	assert(!morph::takeoffActive(op, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER, false));
	cfg.mode = MorphSequence::Manual; in.taking_off = false;
	tick(); assert(out.phase == Out::PHASE_HOLD && out.angle[0] == 0.f);

	// Instance 0 may face forward; only a fresh, in-range downward instance qualifies.
	distance_sensor_s sensor{};
	sensor.timestamp = in.now; sensor.signal_quality = -1;
	sensor.min_distance = 0.1f; sensor.max_distance = 10.f; sensor.current_distance = 0.3f;
	assert(!morph::downwardRange(sensor, in.now));
	sensor.orientation = distance_sensor_s::ROTATION_DOWNWARD_FACING;
	assert(morph::downwardRange(sensor, in.now));
	sensor.current_distance = 0.05f; assert(!morph::downwardRange(sensor, in.now));
	sensor.current_distance = 0.3f; sensor.signal_quality = 0; assert(!morph::downwardRange(sensor, in.now));
	sensor.signal_quality = -1; assert(!morph::downwardRange(sensor, in.now + 100000));
	assert(morph::groundModeNeedsOpenArms(vehicle_status_s::NAVIGATION_STATE_STAB));
	assert(morph::groundModeNeedsOpenArms(vehicle_status_s::NAVIGATION_STATE_OFFBOARD));
	assert(morph::groundModeNeedsOpenArms(255));
	assert(!morph::groundModeNeedsOpenArms(vehicle_status_s::NAVIGATION_STATE_POSCTL));
	puts("PASS: 12-18 degree projection, final range fallback/timeout/recovery and invalid motion guards");
	puts("PASS: median time alignment, actuator lag at full fold rate and bounded stalled reference");
	puts("PASS: authorized low-height Hold opening, manual/failsafe exit, 0.035 rad completion and range validity");
}

int main()
{
	reviewRegression();
	using Out = MorphSequence::Output;
	MorphSequence seq;
	MorphSequence::Config cfg{0, 0.25f, 0.42f, 0.38f, 0.12f, 0.35f, 0.2f};
	MorphSequence::Input in{1000000, 1000000, 0, 1.05f, 1.05f, NAN, 0.f, 0.02f,
				true, false, true, false, false, true, true, 0.f, 0};
	Out out{};
	auto tick = [&]() {
		in.now += 20000;
		in.sample = in.now;
		return seq.step(in, cfg, out);
	};
	assert(!tick());
	cfg.mode = 1;
	assert(tick() && out.phase == Out::PHASE_BENCH && out.angle[0] < in.left);
	in.armed = true;
	assert(!tick());
	cfg.mode = 2;
	in.taking_off = true;
	assert(tick() && !seq.permit_takeoff && out.phase == Out::PHASE_OPENING);
	in.left = in.right = 0.4f;
	assert(tick() && seq.permit_takeoff);
	cfg.lift = -1.f;
	assert(tick() && !seq.permit_takeoff);
	cfg.lift = 0.42f;
	in.landed = false;

	for (int i = 0; i < 20; ++i) {
		assert(tick() && out.phase == Out::PHASE_OPENING);
	}

	in.vz = -0.2f;
	in.z = -0.03f;

	for (int i = 0; i < 12; ++i) {
		assert(tick() && out.phase == Out::PHASE_OPENING);
	}

	in.z = -1.f;
	++in.z_reset_counter;
	assert(tick() && out.phase == Out::PHASE_OPENING);
	in.z = -1.14f;
	in.vz = -0.2f;
	assert(tick() && out.phase == Out::PHASE_OPENING);
	in.vz = 0.f;
	assert(tick() && out.phase == Out::PHASE_OPENING);
	in.vz = -0.2f;

	for (int i = 0; i < 8; ++i) {
		assert(tick() && out.phase == Out::PHASE_OPENING);
	}

	assert(tick() && out.phase == Out::PHASE_FLIGHT);
	in.taking_off = false;
	in.landing = true;
	in.left = in.right = cfg.preland;
	assert(tick() && out.phase == Out::PHASE_PRELAND);
	in.range = 0.08f;
	in.range_sample = in.now;

	for (int i = 0; i < 10; ++i) {
		assert(tick() && out.phase == Out::PHASE_PRELAND); // one low frame cannot trigger
	}

	in.right = 0.1f;
	assert(!tick());
	in.right = in.left;
	in.feedback_valid = false;
	assert(!tick());
	in.feedback_valid = true;
	in.sample = in.now - 250000;
	assert(!seq.step(in, cfg, out));
	in.vz = 1.f;

	for (int i = 0; i < 10; ++i) {
		in.range_sample = in.now;
		assert(tick() && out.phase == Out::PHASE_PRELAND);
	}

	in.vz = 0.15f;

	for (int i = 0; i < 12; ++i) {
		in.range_sample = in.now;
		assert(tick());
	}

	assert(out.phase == Out::PHASE_FINAL && out.rate_limit == cfg.final_rate);
	in.range = NAN;
	assert(tick() && out.phase == Out::PHASE_FINAL);
	in.landed = true;
	assert(tick() && out.phase == Out::PHASE_GROUND);
	MorphSequence folded;
	cfg.lift = 1.05f;
	cfg.preland = 0.f;
	in.landing = false;
	in.taking_off = true;
	in.landed = true;
	in.vz = 0.f;
	in.z = 0.f;
	in.left = in.right = 1.04f;
	auto update = [&]() {
		in.now += 20000;
		in.sample = in.now;
		in.range_sample = in.now;
		assert(folded.step(in, cfg, out));
	};
	update();
	assert(folded.permit_takeoff && out.angle[0] >= in.left);
	in.left = in.right = 1.0f;
	update();
	assert(!folded.permit_takeoff);
	in.left = in.right = 1.045f;
	in.landed = false;

	for (int i = 0; i < 25; ++i) {
		update();
		assert(out.angle[0] >= 1.04f && out.phase == Out::PHASE_OPENING);
	}

	in.z = -0.2f;
	in.vz = -0.3f;

	for (int i = 0; i < 12; ++i) {
		update();
	}

	assert(out.phase == Out::PHASE_FLIGHT && out.angle[0] < in.left);
	in.left = 0.21f;
	in.right = 0.23f;
	in.taking_off = false;
	in.landing = true;
	in.vz = 0.25f;
	in.range = 2.f;

	for (int i = 0; i < 40; ++i) {
		update();
	}

	assert(out.phase == Out::PHASE_PRELAND && std::fabs(out.angle[0] - in.left) < 1e-5f && std::fabs(out.angle[1] - in.right) < 1e-5f);
	in.range = cfg.height * 0.9f;

	for (int i = 0; i < 9; ++i) {
		update();
	}

	assert(out.phase == Out::PHASE_FINAL && out.angle[0] > in.left);
	// At one range, fast descent must start a fold which slow descent defers.
	MorphSequence adaptive;
	cfg.height = -1.f;
	cfg.end_range = 0.14f;
	cfg.final_rate = 0.74f;
	in.left = in.right = 0.f;
	in.vz = 0.10f;
	in.range = 0.76f;
	auto advance = [&](bool new_range = true) {
		in.now += 20000;
		in.sample = in.now;

		if (new_range) {
			in.range_sample = in.now;
			in.range -= in.vz * 0.02f;
		}

		assert(adaptive.step(in, cfg, out));
	};

	for (int i = 0; i < 20; ++i) {
		advance();
		assert(out.phase == Out::PHASE_PRELAND);
	}

	in.vz = 0.32f;

	for (int i = 0; i < 12; ++i) {
		advance();
	}

	assert(out.phase == Out::PHASE_FINAL);
	const float fast_rate = out.rate_limit;
	const float physical_range = in.range;
	in.vz *= 0.5f;
	advance();
	assert(std::fabs(2.f * out.rate_limit - fast_rate) < 0.035f);
	in.range = 0.01f;
	advance();
	assert(std::fabs(2.f * out.rate_limit - fast_rate) < 0.035f);
	in.range = physical_range;
	in.vz = 0.f;
	const float held = out.angle[0];
	advance();
	assert(out.rate_limit == 0.f && out.angle[0] == held);
	in.vz = -0.2f;
	advance();
	assert(out.rate_limit == 0.f && out.angle[0] == held);
	in.vz = 0.4f;

	for (int i = 0; i < 40; ++i) {
		advance(false);
	}

	assert(out.rate_limit == 0.f);
	in.range = cfg.end_range;

	for (int i = 0; i < 3; ++i) {
		advance();
	}

	assert(out.rate_limit == cfg.final_rate);
	in.landed = true;
	advance();
	assert(out.phase == Out::PHASE_GROUND);
	// Local velocity is biased to zero, but measured height falls steadily.
	MorphSequence biased;
	in.landed = false;
	in.vz = 0.f;
	in.range = 0.7f;
	in.left = in.right = 0.f;

	for (int i = 0; i < 160; ++i) {
		in.now += 20000;
		in.range_sample = in.sample = in.now;
		in.range -= 0.004f;
		assert(biased.step(in, cfg, out));
	}

	assert(out.phase == Out::PHASE_FINAL && out.rate_limit > 0.1f);

	for (int i = 0; i < 64; ++i) {
		in.now += 20000;
		in.range_sample = in.sample = in.now;
		assert(biased.step(in, cfg, out));
	}

	assert(out.rate_limit == 0.f);
	// Leaving an automatic sequence captures both measured joints independently.
	cfg.mode = MorphSequence::Manual;
	in.left = 0.42f;
	in.right = 0.45f;

	for (const bool armed : {false, true, false}) {
		in.armed = armed;
		in.landed = !armed;
		assert(tick() && out.phase == Out::PHASE_HOLD);
		assert(fabsf(out.angle[0] - in.left) < 1e-5f && fabsf(out.angle[1] - in.right) < 1e-5f);
	}
	cfg.manual_angle = 0.f;
	assert(tick() && out.angle[0] < in.left && out.angle[0] >= in.left - cfg.rate * in.dt - 1e-5f);
	morph_arm_feedback_s feedback{};
	feedback.valid_mask = 3;
	feedback.timestamp_sample = in.now;
	assert(morph::at(feedback, in.now, 0.f));
	feedback.angle[1] = 0.04f;
	assert(!morph::at(feedback, in.now, 0.f));
	feedback.angle[1] = 0.f;
	assert(!morph::at(feedback, in.now + 150000, 0.f));
	feedback.valid_mask = 1;
	assert(!morph::at(feedback, in.now, 0.f));
	puts("PASS: manual ground/air handoff, independent pose hold and measured full-extension gate");
	puts("PASS: sustained range closure with biased vertical velocity and subsequent hover");
	puts("PASS: speed-dependent onset, rate scaling, hover, climb, stale range, outlier and speed cap");
	puts("PASS: folded liftoff, climb confirmation, independent entry-pose hold, near-ground folding");
	puts("PASS: native bypass, bench interlock, takeoff gate, opening, flight, preland, range debounce, feedback faults, descent speed, final fold, touchdown");
}
