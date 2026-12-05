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

namespace
{
constexpr unsigned x500_rotor_count = 4;
constexpr float x500_max_speed_rad_s = 1000.0f;
constexpr double rad_s_to_rpm = 60.0 / (2.0 * 3.141592653589793);
constexpr float x500_max_rpm = x500_max_speed_rad_s * static_cast<float>(rad_s_to_rpm);
constexpr double x500_joint_rad_s_to_rpm = 10.0 * rad_s_to_rpm;
constexpr hrt_abstime rpm_timeout_us = 200000;
}

bool GZMixingInterfaceESC::init(const std::string &world_name, const std::string &model_name)
{
	if (pthread_mutex_init(&_node_mutex, nullptr) != 0) {
		PX4_ERR("failed to initialize ESC interface mutex");
		return false;
	}

	_use_x500_joint_rpm = (model_name == "x500_0");

	if (_use_x500_joint_rpm) {
		_rpm_ctrl.setMaxRpm(x500_max_rpm);
		_rpm_ctrl.setGains({0.5f, 1.0f, 0.0f, 0.5f});
	}

	const std::string motor_speed_topic = "/" + model_name + "/command/motor_speed";
	_actuators_pub = _node.Advertise<gz::msgs::Actuators>(motor_speed_topic);

	if (!_actuators_pub.Valid()) {
		PX4_ERR("failed to advertise %s", motor_speed_topic.c_str());
		return false;
	}

	_esc_status_pub.advertise();

	if (_use_x500_joint_rpm) {
		_rpm_info_pub.advertise();

		const std::string joint_state_topic =
			"/world/" + world_name + "/model/" + model_name + "/joint_state";

		if (!_node.Subscribe(joint_state_topic, &GZMixingInterfaceESC::jointStateCallback, this)) {
			PX4_ERR("failed to subscribe to %s", joint_state_topic.c_str());
			return false;
		}

		PX4_INFO("Rotor joint state topic: %s", joint_state_topic.c_str());
	}

	if (!_node.Subscribe(motor_speed_topic, &GZMixingInterfaceESC::motorSpeedCallback, this)) {
		PX4_ERR("failed to subscribe to %s", motor_speed_topic.c_str());
		return false;
	}

	ScheduleNow();
	return true;
}

bool GZMixingInterfaceESC::updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs,
		unsigned num_control_groups_updated)
{
	unsigned active_output_count = 0;

	while (active_output_count < num_outputs && _mixing_output.isFunctionSet(active_output_count)) {
		++active_output_count;
	}

	if (active_output_count == 0 || !_actuators_pub.Valid()) {
		return false;
	}

	gz::msgs::Actuators rotor_velocity_message;
	rotor_velocity_message.mutable_velocity()->Resize(active_output_count, 0);

	// Gazebo recibe el mando original en los canales sin corrección válida.
	for (unsigned i = 0; i < active_output_count; ++i) {
		rotor_velocity_message.set_velocity(i, outputs[i]);
	}

	if (!_use_x500_joint_rpm) {
		return _actuators_pub.Publish(rotor_velocity_message);
	}

	const hrt_abstime now = hrt_absolute_time();
	const float dt = (_last_rpm_update > 0 && now > _last_rpm_update)
			 ? static_cast<float>(now - _last_rpm_update) * 1e-6f
			 : 0.0f;

	_last_rpm_update = now;

	rpm_controller_info_s info{};
	info.timestamp = now;
	info.num_motors = static_cast<uint8_t>(math::min(active_output_count, x500_rotor_count));

	for (unsigned i = 0; i < info.num_motors; ++i) {
		const hrt_abstime sample_time = _rotor_rpm_timestamp[i];
		const bool fresh_rpm = sample_time != 0 && now >= sample_time
				       && now - sample_time < rpm_timeout_us;

		const float sp_norm = math::constrain(outputs[i] / x500_max_speed_rad_s, 0.0f, 1.0f);

		// La referencia sigue siendo conocida aunque se pierda la medida.
		info.rpm_setpoint[i] = sp_norm * x500_max_rpm;
		info.rpm_measured[i] = fresh_rpm ? static_cast<float>(_rotor_rpm[i]) : NAN;
		info.rpm_error[i] = info.rpm_setpoint[i] - info.rpm_measured[i];

		if (!fresh_rpm || outputs[i] <= 0.0f || dt <= 0.0f || dt >= 0.2f) {
			if (_rpm_ctrl.lastCmdNorm(i) > 0.0f) {
				PX4_WARN("Motor %u reset: mando=%.2f rad/s, dt=%.3f ms, rpm_fresca=%d",
					 i + 1, (double)outputs[i], (double)(dt * 1000.0f), (int)fresh_rpm);
			}

			_rpm_ctrl.reset(i);

			// Con mando positivo, NaN indica que este ciclo usó el mando original.
			info.cmd_norm[i] = outputs[i] <= 0.0f ? 0.0f : NAN;
			continue;
		}

		const float cmd_norm = _rpm_ctrl.update(i, sp_norm, info.rpm_measured[i], dt);

		info.rpm_setpoint[i] = _rpm_ctrl.setpointRpm(i);
		info.rpm_error[i] = info.rpm_setpoint[i] - info.rpm_measured[i];
		info.cmd_norm[i] = cmd_norm;

		rotor_velocity_message.set_velocity(i, cmd_norm * x500_max_speed_rad_s);
	}

	// Gazebo recibe velocidades en rad/s. dshot_command[] queda a cero en SITL.
	const bool published = _actuators_pub.Publish(rotor_velocity_message);

	if (published) {
		_rpm_info_pub.publish(info);
	}

	return published;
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
	const int limited_escs = math::min(actuators.velocity_size(), (int)esc_status_s::CONNECTED_ESC_MAX);
	esc_status.esc_count = limited_escs;

	for (int i = 0; i < limited_escs; ++i) {
		if (_use_x500_joint_rpm) {
			if (static_cast<unsigned>(i) < x500_rotor_count && _rotor_rpm_timestamp[i] != 0
			    && hrt_elapsed_time(&_rotor_rpm_timestamp[i]) < rpm_timeout_us) {
				esc_status.esc[i].timestamp = _rotor_rpm_timestamp[i];
				esc_status.esc[i].esc_rpm = _rotor_rpm[i];
				esc_status.esc_online_flags |= 1 << i;
			}

		} else {
			esc_status.esc[i].timestamp = hrt_absolute_time();
			esc_status.esc[i].esc_rpm = actuators.velocity(i);
			esc_status.esc_online_flags |= 1 << i;
		}

		// Conserva el criterio de armado del puente de simulación.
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

	static constexpr const char *joint_names[x500_rotor_count] = {
		"rotor_0_joint", "rotor_1_joint", "rotor_2_joint", "rotor_3_joint"
	};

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

		for (unsigned i = 0; i < x500_rotor_count; ++i) {
			if (joint.name() == joint_names[i]) {
				_rotor_rpm[i] = static_cast<int32_t>(
						std::lround(std::fabs(velocity) * x500_joint_rad_s_to_rpm));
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
	}

	pthread_mutex_unlock(&_node_mutex);
}
