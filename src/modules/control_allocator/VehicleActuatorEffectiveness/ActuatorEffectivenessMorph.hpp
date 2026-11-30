#pragma once

#include "ActuatorEffectivenessMultirotor.hpp"
#include <uORB/topics/morph_arm_feedback.h>

// Reference positions use the fully extended frame. CAD hinge-to-hub offsets
// are in FRD. Update the configured reference arms by the measured motion.
class ActuatorEffectivenessMorph final : public ActuatorEffectivenessMultirotor
{
public:
	using ActuatorEffectivenessMultirotor::ActuatorEffectivenessMultirotor;
	const char *name() const override { return "Articulated quadrotor"; }

	bool getEffectivenessMatrix(Configuration &config, EffectivenessUpdateReason reason) override
	{
		morph_arm_feedback_s sample{};

		if (_feedback.update(&sample) && sample.valid_mask == 3 && sample.timestamp_sample > _last_sample
		    && hrt_elapsed_time(&sample.timestamp_sample) < 150_ms
		    && validAngle(sample.angle[0]) && validAngle(sample.angle[1])) {
			_last_sample = sample.timestamp_sample;
			_angle[0] = math::constrain(sample.angle[0], 0.f, 1.05f);
			_angle[1] = math::constrain(sample.angle[1], 0.f, 1.05f);

		} else if (reason == EffectivenessUpdateReason::NO_EXTERNAL_UPDATE) {
			return false;
		}

		auto geometry = _mc_rotors.geometry();

		if (geometry.num_rotors != 4) {
			return false;
		}

		for (int i = 0; i < 4; ++i) {
			const bool right = i == 0 || i == 3;
			const float side = right ? 1.f : -1.f;
			const float angle = side * _angle[right ? 1 : 0];
			const float s = sinf(angle);
			const float c = cosf(angle);
			const float y = side * 0.015f;
			const float z = -0.00485f;
			geometry.rotors[i].position(1) += (c - 1.f) * y - s * z;
			geometry.rotors[i].position(2) += s * y + (c - 1.f) * z;
			geometry.rotors[i].axis = matrix::Vector3f(0.f, s, -c);
		}

		auto &matrix = config.effectiveness_matrices[config.selected_matrix];
		const int count = ActuatorEffectivenessRotors::computeEffectivenessMatrix(geometry, matrix);

		// The position controller requests vertical body thrust; four motors
		// cannot independently track lateral force as a fifth control axis.
		for (int i = 0; i < count; ++i) {
			matrix(4, i) = 0.f;
		}

		config.actuatorsAdded(ActuatorType::MOTORS, count);
		return true;
	}

private:
	static bool validAngle(float angle) { return PX4_ISFINITE(angle) && angle >= -0.03f && angle <= 1.08f; }
	uORB::Subscription _feedback{ORB_ID(morph_arm_feedback)};
	uint64_t _last_sample{};
	float _angle[2] {};
};
