/*
 * drive_log.h
 *
 * 주행 떨림 분석용 고속 기록 (RAM 링 버퍼).
 * 10 ms마다 엔코더 원시 카운트, 듀티, 제어기가 본 속도, 제어 목표, IMU gz,
 * heading hold 보정값을 한 칸씩 RAM에 쌓는다.
 * UART telemetry(ROS 계약)는 건드리지 않는다. 상위 컴퓨터가 SWD(openocd)로 읽어
 * 단위가 붙은 CSV와 표로 바꾼다 (robot_ros2_ws/tools/drive_log_ocd.py).
 * DRIVE_LOG_ENABLE을 0으로 빌드하면 기록 코드가 빠진다.
 */

#ifndef INC_DRIVE_LOG_H_
#define INC_DRIVE_LOG_H_

#include "robot_control.h"

#define DRIVE_LOG_ENABLE 1U
#define DRIVE_LOG_MAGIC 0x474F4C44UL   /* "DLOG" */
#define DRIVE_LOG_VERSION 1U
#define DRIVE_LOG_CAPACITY 512U        /* 10 ms x 512 = 5.12 s (상위 컴퓨터가 0.25 s마다 읽어 감) */
#define DRIVE_LOG_PERIOD_MS 10U

/* 한 칸 36 byte. 순서·크기를 바꾸면 DRIVE_LOG_VERSION과 tools/drive_log_ocd.py를 같이 바꾼다. */
typedef struct {
	uint32_t seq;                 /* 기록 순번 (쓸 때의 write_count, 덮어쓴 칸 확인용) */
	uint32_t cycles;              /* DWT 사이클 카운터 (core_clock_hz로 나누면 초) */
	uint32_t encoder_left;        /* 왼쪽 엔코더 타이머 CNT 원시값 (TIM2, 32비트) */
	uint32_t encoder_right;       /* 오른쪽 엔코더 타이머 CNT 원시값 (TIM3, 16비트) */
	int16_t duty_left_x100;       /* 듀티 % x 100, 부호 = 회전 방향 */
	int16_t duty_right_x100;
	int16_t speed_left_x10;       /* 제어기가 본 속도 mm/s x 10 */
	int16_t speed_right_x10;
	int16_t target_left_x10;      /* 가속 제한을 거친 제어 목표 속도 mm/s x 10 */
	int16_t target_right_x10;
	int16_t gz_mrad_s;            /* IMU 각속도 z mrad/s (배율 보정 후) */
	int16_t heading_corr_mrad_s;  /* heading hold 보정 각속도 mrad/s */
	uint16_t imu_count;           /* 자이로 보고서 누적 수 하위 16비트 (값이 바뀌면 새 IMU 값) */
	uint8_t control_ticks;        /* 직전 칸 이후 제어 계산 횟수 */
	uint8_t flags;                /* bit0 heading hold 동작 중, bit1 IMU 유효 */
} DriveLogSample;

typedef struct {
	uint32_t magic;
	uint16_t version;
	uint16_t sample_size;
	uint16_t capacity;
	uint16_t period_ms;
	uint32_t core_clock_hz;
	volatile uint32_t enable;       /* 1이면 기록 (상위 컴퓨터가 SWD로 0/1을 쓴다) */
	volatile uint32_t write_count;  /* 지금까지 쓴 칸 수. 다음 칸 = write_count % capacity */
	DriveLogSample samples[DRIVE_LOG_CAPACITY];
} DriveLog;

extern DriveLog g_drive_log;

/* 부팅 시 1회. DWT 사이클 카운터를 켜고 머리 정보를 채운다. */
void DriveLog_Init(void);

/* 제어 계산을 한 번 할 때마다 호출 (제어 주기 실측용). */
void DriveLog_NoteControl(void);

/* while(1)에서 매번 호출. DRIVE_LOG_PERIOD_MS마다 한 칸 기록한다. */
void DriveLog_Process(uint32_t now_ms, const Robot *robot);

#endif /* INC_DRIVE_LOG_H_ */
