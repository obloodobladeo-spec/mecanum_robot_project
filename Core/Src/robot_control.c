/*
 * robot_control.c
 *
 *  Created on: 2026. 10. 21.
 *      Author: heosi
 */


#include "robot_control.h"
#include <math.h>

#define ROBOT_PI 3.14159265f

static float rotation_radius_mm(const Robot *robot)
{
	return 0.5f * (robot->wheel_track_mm + robot->wheel_base_mm);
}

static float vy_sign(const Robot *robot)
{
	return (robot->vy_sign < 0.0f) ? -1.0f : 1.0f;
}

void Robot_SetVelocity(
	Robot *robot,
	float linear_speed_mm_s,
	float side_speed_mm_s,
	float angular_speed_rad_s)
{
	const float vx = linear_speed_mm_s;
	const float vy = vy_sign(robot) * side_speed_mm_s;
	const float turn = angular_speed_rad_s * rotation_radius_mm(robot);

	float target[WHEEL_COUNT];
	target[WHEEL_FL] = vx - vy - turn;
	target[WHEEL_FR] = vx + vy + turn;
	target[WHEEL_RL] = vx + vy - turn;
	target[WHEEL_RR] = vx - vy + turn;

	float max_target = 0.0f;
	for (uint32_t i = 0U; i < WHEEL_COUNT; i++) {
		if (!isfinite(target[i])) {
			for (uint32_t j = 0U; j < WHEEL_COUNT; j++) {
				Motor_Stop(robot->wheels[j]);
			}
			return;
		}
		max_target = fmaxf(max_target, fabsf(target[i]));
	}

	/* 한 바퀴라도 제한을 넘으면 4바퀴를 같은 비율로 줄여 이동 방향을 유지한다. */
	if (max_target > MOTOR_SPEED_LIMIT_MM_S) {
		const float scale = MOTOR_SPEED_LIMIT_MM_S / max_target;
		for (uint32_t i = 0U; i < WHEEL_COUNT; i++) {
			target[i] *= scale;
		}
	}

	for (uint32_t i = 0U; i < WHEEL_COUNT; i++) {
		Motor_SetTargetSpeed(robot->wheels[i], target[i]);
	}
}

void Robot_SetFeedforward(
	Robot *robot,
	float linear_speed_mm_s,
	float side_speed_mm_s,
	float angular_speed_rad_s)
{
	/* 정지 명령이 아니면 모든 속도·회전에 적용한다. */
	const uint8_t enable =
		(linear_speed_mm_s != 0.0f || side_speed_mm_s != 0.0f ||
		 angular_speed_rad_s != 0.0f) ? 1U : 0U;

	for (uint32_t i = 0U; i < WHEEL_COUNT; i++) {
		Motor_SetFeedforward(robot->wheels[i], enable);
	}
}

static float wrap_pi(float angle)
{
	while (angle > ROBOT_PI) {
		angle -= 2.0f * ROBOT_PI;
	}
	while (angle < -ROBOT_PI) {
		angle += 2.0f * ROBOT_PI;
	}
	return angle;
}

static void heading_hold_reset(HeadingHold *hold)
{
	hold->active = 0U;
	hold->error_rad = 0.0f;
	hold->slow_error_rad = 0.0f;
	hold->integral = 0.0f;
	hold->correction_rad_s = 0.0f;
}

float Robot_HeadingHold(
	Robot *robot,
	float linear_speed_mm_s,
	float side_speed_mm_s,
	float angular_speed_rad_s,
	uint8_t imu_valid,
	float imu_yaw_rad,
	uint32_t sample_dt_ms)
{
	HeadingHold *hold = &robot->hold;

	/* 회전 명령이 있거나 정지 명령이면 개입하지 않는다. 옆 이동·대각선 이동도 방향을 유지한다. */
	if (angular_speed_rad_s != 0.0f ||
	    (linear_speed_mm_s == 0.0f && side_speed_mm_s == 0.0f) ||
	    sample_dt_ms == 0U) {
		heading_hold_reset(hold);
		return angular_speed_rad_s;
	}

	const uint8_t use_imu = (imu_valid != 0U && isfinite(imu_yaw_rad)) ? 1U : 0U;
	const float imu_yaw = HEADING_IMU_SIGN * imu_yaw_rad;
	const float encoder_yaw = robot->state.yaw_rad;
	const int8_t direction = (int8_t)(
		((linear_speed_mm_s > 0.0f) ? 1 : (linear_speed_mm_s < 0.0f) ? -1 : 0)
		+ 3 * ((side_speed_mm_s > 0.0f) ? 1 : (side_speed_mm_s < 0.0f) ? -1 : 0));

	/* 직진 시작·방향 전환 시 두 센서의 현재 yaw를 기준으로 잡는다. */
	if (hold->active == 0U || hold->direction != direction) {
		heading_hold_reset(hold);
		hold->active = 1U;
		hold->use_imu = use_imu;
		hold->direction = direction;
		hold->reference_rad = encoder_yaw;
		hold->imu_reference_rad = imu_yaw;
		return 0.0f;
	}

	/* IMU가 끊겼다 돌아오면 IMU 기준만 현재 값으로 다시 잡고 적분은 유지한다.
	 * 그 사이 오차는 엔코더 적분으로 이어 간다. */
	if (use_imu != 0U && hold->use_imu == 0U) {
		hold->imu_reference_rad = imu_yaw
			- wrap_pi(hold->reference_rad - encoder_yaw);
	}
	hold->use_imu = use_imu;

	const float dt_s = (float)sample_dt_ms / 1000.0f;
	const float error = wrap_pi(hold->reference_rad - encoder_yaw);
	const float slow_error = (use_imu != 0U)
		? wrap_pi(hold->imu_reference_rad - imu_yaw)
		: error;

	/* 엔코더 P + (IMU가 엔코더보다 더 본 실제 틀어짐) P */
	const HeadingConfig *cfg = &robot->heading;
	const float p_output = cfg->kp_encoder * error
		+ ((use_imu != 0U) ? cfg->kp_imu * wrap_pi(slow_error - error) : 0.0f);
	const float i_candidate = hold->integral + slow_error * dt_s;
	float output = p_output + cfg->ki * i_candidate;

	/* 제한에 걸린 방향으로는 적분을 더 쌓지 않는다. */
	if (output > cfg->max_corr_rad_s) {
		output = cfg->max_corr_rad_s;
		if (slow_error < 0.0f) {
			hold->integral = i_candidate;
		}
	}
	else if (output < -cfg->max_corr_rad_s) {
		output = -cfg->max_corr_rad_s;
		if (slow_error > 0.0f) {
			hold->integral = i_candidate;
		}
	}
	else {
		hold->integral = i_candidate;
	}

	hold->error_rad = error;
	hold->slow_error_rad = slow_error;
	hold->correction_rad_s = output;
	return output;
}

void Robot_Update(Robot *robot, uint32_t sample_dt_ms){
	if (sample_dt_ms == 0U){
		return;
	}

	for (uint32_t i = 0U; i < WHEEL_COUNT; i++) {
		Motor_Update(robot->wheels[i], sample_dt_ms);
	}

	/* 메카넘 순기구학: 바퀴 4개 이동 거리 -> 로봇 축 이동 (역기구학의 역) */
	const float fl = robot->wheels[WHEEL_FL]->state.delta_distance_mm;
	const float fr = robot->wheels[WHEEL_FR]->state.delta_distance_mm;
	const float rl = robot->wheels[WHEEL_RL]->state.delta_distance_mm;
	const float rr = robot->wheels[WHEEL_RR]->state.delta_distance_mm;

	const float dx = 0.25f * (fl + fr + rl + rr);
	const float dy = 0.25f * vy_sign(robot) * (-fl + fr + rl - rr);
	const float dyaw = 0.25f * (-fl + fr - rl + rr) / rotation_radius_mm(robot);

	robot->state.delta_s_mm = dx;
	robot->state.delta_side_mm = dy;
	robot->state.delta_yaw_rad = dyaw;

	/* 속도는 바퀴별 평균 속도(speed_window)로 계산한다 (주기별 이동량보다 덜 출렁인다). */
	const float sfl = robot->wheels[WHEEL_FL]->state.speed_mm_s;
	const float sfr = robot->wheels[WHEEL_FR]->state.speed_mm_s;
	const float srl = robot->wheels[WHEEL_RL]->state.speed_mm_s;
	const float srr = robot->wheels[WHEEL_RR]->state.speed_mm_s;
	robot->state.vx_mm_s = 0.25f * (sfl + sfr + srl + srr);
	robot->state.vy_mm_s = 0.25f * vy_sign(robot) * (-sfl + sfr + srl - srr);
	robot->state.w_rad_s = 0.25f * (-sfl + sfr - srl + srr) / rotation_radius_mm(robot);

	const float mid_yaw_rad = robot->state.yaw_rad + dyaw * 0.5f;
	const float c = cosf(mid_yaw_rad);
	const float sn = sinf(mid_yaw_rad);

	robot->state.x_mm += dx * c - dy * sn;
	robot->state.y_mm += dx * sn + dy * c;
	robot->state.yaw_rad += dyaw;
}
