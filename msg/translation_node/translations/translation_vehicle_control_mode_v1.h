/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

#include <px4_msgs_old/msg/vehicle_control_mode_v0.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>

class VehicleControlModeV1Translation
{
public:
	using MessageOlder = px4_msgs_old::msg::VehicleControlModeV0;
	static_assert(MessageOlder::MESSAGE_VERSION == 0);

	using MessageNewer = px4_msgs::msg::VehicleControlMode;
	static_assert(MessageNewer::MESSAGE_VERSION == 1);

	static constexpr const char *kTopic = "fmu/out/vehicle_control_mode";

	static void fromOlder(const MessageOlder &older, MessageNewer &newer)
	{
		copyCommonFields(older, newer);
		newer.flag_control_mc_flip_enabled = false;
	}

	static void toOlder(const MessageNewer &newer, MessageOlder &older)
	{
		copyCommonFields(newer, older);
	}

private:
	template<typename Source, typename Destination>
	static void copyCommonFields(const Source &from, Destination &to)
	{
		to.timestamp = from.timestamp;
		to.flag_armed = from.flag_armed;
		to.flag_multicopter_position_control_enabled = from.flag_multicopter_position_control_enabled;
		to.flag_control_manual_enabled = from.flag_control_manual_enabled;
		to.flag_control_auto_enabled = from.flag_control_auto_enabled;
		to.flag_control_offboard_enabled = from.flag_control_offboard_enabled;
		to.flag_control_position_enabled = from.flag_control_position_enabled;
		to.flag_control_velocity_enabled = from.flag_control_velocity_enabled;
		to.flag_control_altitude_enabled = from.flag_control_altitude_enabled;
		to.flag_control_climb_rate_enabled = from.flag_control_climb_rate_enabled;
		to.flag_control_acceleration_enabled = from.flag_control_acceleration_enabled;
		to.flag_control_attitude_enabled = from.flag_control_attitude_enabled;
		to.flag_control_rates_enabled = from.flag_control_rates_enabled;
		to.flag_control_allocation_enabled = from.flag_control_allocation_enabled;
		to.flag_control_termination_enabled = from.flag_control_termination_enabled;
		to.source_id = from.source_id;
	}
};

class ConfigControlSetpointsV1Translation : public VehicleControlModeV1Translation
{
public:
	static constexpr const char *kTopic = "fmu/in/config_control_setpoints";
};

REGISTER_TOPIC_TRANSLATION_DIRECT(VehicleControlModeV1Translation);
REGISTER_TOPIC_TRANSLATION_DIRECT(ConfigControlSetpointsV1Translation);
