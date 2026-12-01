/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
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

#ifndef TARGET_ABSOLUTE_HPP
#define TARGET_ABSOLUTE_HPP

#include <uORB/topics/target_gnss.h>

using namespace time_literals;

class MavlinkStreamTargetAbsolute : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamTargetAbsolute(mavlink); }

	static constexpr const char *get_name_static() { return "TARGET_ABSOLUTE"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_TARGET_ABSOLUTE; }
	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _mavlink->getProtocolVersion() == 2 && _target_gnss_out_sub.advertised()
		       ? MAVLINK_MSG_ID_TARGET_ABSOLUTE_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamTargetAbsolute(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _target_gnss_out_sub{ORB_ID(target_gnss_out)};

	bool send() override
	{
		target_gnss_s target{};

		if (_mavlink->getProtocolVersion() != 2 || !_target_gnss_out_sub.update(&target) ||
		    !target.abs_pos_updated || target.timestamp_sample == 0 || hrt_elapsed_time(&target.timestamp_sample) > 1_s) {
			return false;
		}

		mavlink_target_absolute_t msg{};
		// The PX4 receiver synchronizes this timestamp against the sender's MAVLink boot clock.
		msg.timestamp = target.timestamp_sample;
		msg.id = _mavlink->get_system_id();
		msg.sensor_capabilities = TARGET_ABSOLUTE_SENSOR_CAPABILITY_POSITION;
		msg.lat = static_cast<int32_t>(round(target.latitude_deg * 1e7));
		msg.lon = static_cast<int32_t>(round(target.longitude_deg * 1e7));
		msg.alt = target.altitude_msl_m;
		msg.position_std[0] = target.eph;
		msg.position_std[1] = target.epv;

		if (target.vel_ned_updated) {
			msg.sensor_capabilities |= TARGET_ABSOLUTE_SENSOR_CAPABILITY_VELOCITY;
			// Velocity is already in NED. The receiver applies this quaternion to the vector.
			msg.q_target[0] = 1.f;
			msg.vel[0] = target.vel_n_m_s;
			msg.vel[1] = target.vel_e_m_s;
			msg.vel[2] = target.vel_d_m_s;
			msg.vel_std[0] = target.s_acc_m_s;
			msg.vel_std[1] = target.s_acc_m_s;
			msg.vel_std[2] = target.s_acc_m_s;
		}

		mavlink_msg_target_absolute_send_struct(_mavlink->get_channel(), &msg);
		return true;
	}
};

#endif // TARGET_ABSOLUTE_HPP
