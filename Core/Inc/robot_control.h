/*
 * robot_control.h
 *
 *  Created on: 2026. 10. 21.
 *      Author: heosi
 */

#ifndef INC_ROBOT_CONTROL_H_
#define INC_ROBOT_CONTROL_H_

#include "motor_control.h"

/* [구 2륜 차체 값 - 새 알루미늄 메카넘 차체에서 다시 측정 필요]
 * 실효 윤거. 실측 바퀴 중심 간격은 234 mm이지만, 제자리 360° 회전 5회(2026-11-21)에서
 * 엔코더 yaw / IMU yaw = 1.056 (방향별 차이 없음)이 나와 234 x 1.056 = 247 mm로 보정했다.
 * 2026-11-22 캐스터 2개 -> 앞 1개로 변경 후 재측정 5회: 247 x 0.994 = 245.5 mm (표준편차 0.5).
 * 2026-11-22 IMU yaw 배율(1.0053)을 바닥 테이프 실측으로 보정한 뒤, 볼 캐스터 1개·오른쪽 바퀴
 * 둘레 330.7 상태에서 재측정 5회: 243.1 mm (표준편차 0.6, 방향별 차이 없음). 실측 회전 기준 값.
 * 회전 시 바퀴 옆 미끄러짐·캐스터 저항으로 실제 회전이 기하학 계산보다 작기 때문이다.
 * ROS cmd_vel_receiver의 wheel_track_m과 같은 값을 유지한다. */
#define WHEEL_TRACK_MM 217.4f  /* 2026-11-25 실측 바퀴 폭 중심 간 148+32+37.4, 회전 시험 보정 전 */
#define WHEEL_BASE_MM  134.5f  /* 2026-11-25 실측 앞뒤 바퀴 축 간격 */

/* 메카넘 역기구학 (X 배치: 위에서 볼 때 롤러가 로봇 중심을 향해 X 모양)
 *   k = (WHEEL_TRACK_MM + WHEEL_BASE_MM) / 2,  vx 앞 +, vy 왼쪽 +, w 반시계 +
 *   FL = vx - vy - k w    FR = vx + vy + k w
 *   RL = vx + vy - k w    RR = vx - vy + k w
 * 옆 이동 방향이 반대로 나오면 robot.vy_sign(RAM)을 -1로 바꾼다.
 * 옆 이동 명령에 로봇이 회전하거나 거의 안 움직이면 바퀴 배치(X/O)가 반대인 것이므로
 * 좌우 바퀴를 서로 바꿔 단다. */

/* 직진 방향 유지(heading hold): W=0, V!=0 명령일 때만 동작한다.
 * 보정 각속도 = KP * 엔코더 yaw 오차 + KI * IMU yaw 오차 적분 (IMU 없으면 엔코더 오차 적분).
 *  - P(엔코더): 지연 없이 좌우 바퀴 출발 차이·순간 편차를 바로 잡는다. 어느 쪽이 빠른지 가정하지 않는다.
 *  - I(IMU): 바퀴 둘레 차·미끄러짐처럼 엔코더로 안 보이는 실제 방향 차이를 천천히 없앤다.
 * 최대 HEADING_MAX_CORR_RAD_S로 제한. IMU yaw 부호가 반대면 HEADING_IMU_SIGN을 -1로 바꾼다. */
#define HEADING_KP              3.0f   /* (rad/s) / rad, 엔코더 오차 */
#define HEADING_KI              1.0f   /* (rad/s) / (rad*s), IMU 오차 적분 */
/* IMU와 엔코더 yaw 오차의 차이(엔코더가 못 보는 실제 틀어짐)에 거는 P 게인. 0이면 P는 엔코더만. */
#define HEADING_KP_IMU          2.0f   /* (rad/s) / rad */
#define HEADING_MAX_CORR_RAD_S  0.15f
#define HEADING_IMU_SIGN        1.0f

typedef struct {
	float delta_s_mm;      /* 이번 주기 로봇 앞(+x) 방향 이동 */
	float delta_side_mm;   /* 이번 주기 로봇 왼쪽(+y) 방향 이동 */
	float delta_yaw_rad;

	float vx_mm_s;         /* 바퀴 4개로 계산한 로봇 속도 (로봇 축) */
	float vy_mm_s;
	float w_rad_s;

	float x_mm;
	float y_mm;
	float yaw_rad;
} RobotState;

typedef struct {
	uint8_t active;      /* 1 = 직진 방향 유지 중 */
	uint8_t use_imu;     /* 1 = 적분에 IMU yaw 사용, 0 = 엔코더 yaw 사용 */
	int8_t direction;    /* 이동 방향 코드 sign(vx) + 3*sign(vy), 바뀌면 기준을 다시 잡는다 */
	float reference_rad; /* 직진 시작 시 엔코더 yaw */
	float imu_reference_rad; /* 직진 시작(또는 IMU 복귀) 시 IMU yaw */
	float error_rad;     /* 엔코더 yaw 오차 */
	float slow_error_rad; /* 적분에 쓰는 오차 (IMU 또는 엔코더) */
	float integral;      /* rad*s */
	float correction_rad_s;
} HeadingHold;

/* heading hold 게인 (RAM 설정값: 실행 중 SWD로 바꿔 가며 시험할 수 있다. 기본값은 위 HEADING_* 상수) */
typedef struct {
	float kp_encoder;       /* (rad/s)/rad, 엔코더 yaw 오차 */
	float kp_imu;           /* (rad/s)/rad, (IMU - 엔코더) 오차 */
	float ki;               /* (rad/s)/(rad*s), IMU 오차 적분 */
	float max_corr_rad_s;
} HeadingConfig;

/* 바퀴 순서 (메카넘 4륜). 앞 = 로봇 +x 방향. */
typedef enum {
	WHEEL_FL = 0,   /* 앞 왼쪽  */
	WHEEL_FR,       /* 앞 오른쪽 */
	WHEEL_RL,       /* 뒤 왼쪽  (구 차체 motor1) */
	WHEEL_RR,       /* 뒤 오른쪽 (구 차체 motor2) */
	WHEEL_COUNT
} WheelIndex;

typedef struct {
	/* 2026-11-25 4륜 메카넘 차체 (역기구학 V, VY, W) */
	Motor *wheels[WHEEL_COUNT];

	float wheel_track_mm;   /* 좌우 바퀴 간격 (RAM 설정값) */
	float wheel_base_mm;    /* 앞뒤 바퀴 간격 (RAM 설정값) */
	float vy_sign;          /* 옆 이동 부호 보정 1 또는 -1 (RAM 설정값) */
	HeadingConfig heading;

	RobotState state;
	HeadingHold hold;

	/* 제어 계산 주기 ms (RAM 설정값: SWD로 바꿔 가며 시험. 기본 main.c CONTROL_PERIOD_MS) */
	uint32_t control_period_ms;
} Robot;

/* vx 앞 mm/s, vy 왼쪽 mm/s, w 반시계 rad/s. 가장 빠른 바퀴가 제한을 넘으면 전체를 같은 비율로 줄인다. */
void Robot_SetVelocity(
	Robot *robot,
	float linear_speed_mm_s,
	float side_speed_mm_s,
	float angular_speed_rad_s
);

/* 이동 명령(vx 또는 vy가 0이 아님)이고 W=0이면 방향 오차를 보정한 각속도를, 아니면 angular 그대로를 반환한다.
 * P는 엔코더 yaw, I는 imu_valid != 0이면 imu_yaw_rad, 아니면 엔코더 yaw 오차를 쓴다. */
float Robot_HeadingHold(
	Robot *robot,
	float linear_speed_mm_s,
	float side_speed_mm_s,
	float angular_speed_rad_s,
	uint8_t imu_valid,
	float imu_yaw_rad,
	uint32_t sample_dt_ms
);

/* 피드포워드 적용 여부를 정한다. 방향 유지 보정 전의 원래 명령을 넘긴다. */
void Robot_SetFeedforward(
	Robot *robot,
	float linear_speed_mm_s,
	float side_speed_mm_s,
	float angular_speed_rad_s
);

void Robot_Update(
	Robot *robot,
	uint32_t sample_dt_ms
);

#endif /* INC_ROBOT_CONTROL_H_ */
