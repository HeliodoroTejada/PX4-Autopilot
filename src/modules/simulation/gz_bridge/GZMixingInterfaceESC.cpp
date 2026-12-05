/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/
#include <cmath>
#include "GZMixingInterfaceESC.hpp"

bool GZMixingInterfaceESC::init(const std::string &world_name, const std::string &model_name)
{


	_use_x500_joint_rpm = (model_name == "x500_0");
	if (_use_x500_joint_rpm) {
		constexpr float x500_max_speed_rad_s = 1000.0f;
		constexpr float rad_s_to_rpm = 60.0f / (2.0f * 3.14159265f);

		_rpm_ctrl.setMaxRpm(x500_max_speed_rad_s * rad_s_to_rpm);
	}
	const std::string joint_state_topic = "/world/" + world_name + "/model/" + model_name + "/joint_state";
	PX4_INFO("Rotor joint state topic: %s", joint_state_topic.c_str());
	if (!_node.Subscribe(joint_state_topic, &GZMixingInterfaceESC::jointStateCallback, this)) {
		PX4_ERR("failed to subscribe to %s", joint_state_topic.c_str());
		return false;
	}

	// ESC feedback: /x500/command/motor_speed
	std::string motor_speed_topic = "/" + model_name + "/command/motor_speed";

	if (!_node.Subscribe(motor_speed_topic, &GZMixingInterfaceESC::motorSpeedCallback, this)) {
		PX4_ERR("failed to subscribe to %s", motor_speed_topic.c_str());
		return false;
	}

	// output eg /X500/command/motor_speed
	std::string actuator_topic = "/" + model_name + "/command/motor_speed";
	_actuators_pub = _node.Advertise<gz::msgs::Actuators>(actuator_topic);

	if (!_actuators_pub.Valid()) {
		PX4_ERR("failed to advertise %s", actuator_topic.c_str());
		return false;
	}

	_esc_status_pub.advertise();

	pthread_mutex_init(&_node_mutex, nullptr);

	ScheduleNow();

	return true;
}

bool GZMixingInterfaceESC::updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs, unsigned num_control_groups_updated)
{
	unsigned active_output_count = 0;

	for (unsigned i = 0; i < num_outputs; i++) {
		if (_mixing_output.isFunctionSet(i)) {
			active_output_count++;

		} else {
			break;
		}
	}

	if (active_output_count > 0) {
		gz::msgs::Actuators rotor_velocity_message;
		rotor_velocity_message.mutable_velocity()->Resize(active_output_count, 0);


	if (_use_x500_joint_rpm) {
		const hrt_abstime now = hrt_absolute_time();
		const float dt = (_last_rpm_update > 0 && now > _last_rpm_update)
				? static_cast<float>(now - _last_rpm_update) * 1e-6f
				: 0.0f;

		_last_rpm_update = now;

		for (unsigned i = 0; i < active_output_count && i < 4; ++i) {
			const hrt_abstime sample_time = _rotor_rpm_timestamp[i];
			const bool fresh_rpm = sample_time != 0 && now >= sample_time
					&& now - sample_time < 200000;

			if (!fresh_rpm || outputs[i] <= 0.0f || dt <= 0.0f || dt >= 0.2f) {
				if (_rpm_ctrl.lastCmdNorm(i) > 0.0f) {
					PX4_WARN("Motor %u reset: mando=%.2f rad/s, dt=%.3f ms, rpm_fresca=%d",
						i + 1, (double)outputs[i], (double)(dt * 1000.0f), (int)fresh_rpm);
				}

				_rpm_ctrl.reset(i);
				continue;
			}

			const float sp_norm = math::constrain(outputs[i] / 1000.0f, 0.0f, 1.0f);
			const float cmd_norm = _rpm_ctrl.update(i, sp_norm, static_cast<float>(_rotor_rpm[i]), dt);
			rotor_velocity_message.set_velocity(i, cmd_norm * 1000.0f);
		}
	}


		if (_actuators_pub.Valid()) {
			return _actuators_pub.Publish(rotor_velocity_message);
		}
	}

	return false;
}

void GZMixingInterfaceESC::Run()
{
	pthread_mutex_lock(&_node_mutex);
	_mixing_output.update();
	_mixing_output.updateSubscriptions(false);
	pthread_mutex_unlock(&_node_mutex);
}

void GZMixingInterfaceESC::motorSpeedCallback(const gz::msgs::Actuators &actuators)
{
	if (hrt_absolute_time() == 0) {
		return;
	}

	pthread_mutex_lock(&_node_mutex);

	esc_status_s esc_status{};
	int limited_escs = math::min(actuators.velocity_size(), (int)esc_status_s::CONNECTED_ESC_MAX);
	esc_status.esc_count = limited_escs;

	for (int i = 0; i < limited_escs; i++) {
		if (_use_x500_joint_rpm) {
			_rpm_ctrl.setGains({0.5f, 1.0f, 0.0f, 0.5f});  // Kp, Ki, Kd, límite integral
			if (i < 4 && _rotor_rpm_timestamp[i] != 0
				&& hrt_elapsed_time(&_rotor_rpm_timestamp[i]) < 200000) {
				esc_status.esc[i].timestamp = _rotor_rpm_timestamp[i];
				esc_status.esc[i].esc_rpm = _rotor_rpm[i];
				esc_status.esc_online_flags |= 1 << i;
			}

		} else {
			esc_status.esc[i].timestamp = hrt_absolute_time();
			esc_status.esc[i].esc_rpm = actuators.velocity(i);
			esc_status.esc_online_flags |= 1 << i;
		}

		// This is a race condition with the failure detector, for smaller models it always resolves before
		// the failure detector runs, but for larger models (with more than 8 ESCs) the failure detector
		// can run before the velocity of some escs is set > 0. To mitigate this, if one esc has a velocity > 0,
		// we assume all escs are armed.
		if (actuators.velocity(i) > 0) {
			esc_status.esc_armed_flags = (1 << limited_escs) - 1;
		}
	}

	if (esc_status.esc_count > 0) {
		esc_status.timestamp = hrt_absolute_time();
		_esc_status_pub.publish(esc_status);
	}

	pthread_mutex_unlock(&_node_mutex);
}

void GZMixingInterfaceESC::jointStateCallback(const gz::msgs::Model &model)
{
	if (!_use_x500_joint_rpm) {
		return;
	}

	static constexpr const char *joint_names[4] = {
		"rotor_0_joint", "rotor_1_joint", "rotor_2_joint", "rotor_3_joint"
	};

	// Velocidad de la articulación [rad/s] -> RPM de la hélice del X500.
	static constexpr double rpm_factor = 10.0 * 60.0 / (2.0 * 3.141592653589793);

	pthread_mutex_lock(&_node_mutex);
	const hrt_abstime now = hrt_absolute_time();

	for (const auto &joint : model.joint()) {
		if (!joint.has_axis1()) {
			continue;
		}

		const double velocity = joint.axis1().velocity();

		if (!std::isfinite(velocity)) {
			continue;
		}

		for (int i = 0; i < 4; ++i) {
			if (joint.name() == joint_names[i]) {
				_rotor_rpm[i] = static_cast<int32_t>(std::lround(std::fabs(velocity) * rpm_factor));
				_rotor_rpm_timestamp[i] = now;
				break;
			}
		}
	}

	if (now - _last_rotor_log >= 1000000) {
		_last_rotor_log = now;
		PX4_INFO("X500 rotor RPM: %d %d %d %d",
			 (int)_rotor_rpm[0], (int)_rotor_rpm[1],
			 (int)_rotor_rpm[2], (int)_rotor_rpm[3]);
		PX4_INFO("Motor 1: ref=%.0f RPM, medida=%.0f RPM, salida=%.4f",
			(double)_rpm_ctrl.setpointRpm(0),
			(double)_rpm_ctrl.measuredRpm(0),
			(double)_rpm_ctrl.lastCmdNorm(0));
	}

	pthread_mutex_unlock(&_node_mutex);
}
