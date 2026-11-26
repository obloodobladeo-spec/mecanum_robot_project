/*
 * drive_log.c
 *
 * 주행 떨림 분석용 고속 기록. 설명은 drive_log.h.
 */

#include "drive_log.h"
#include "imu_app.h"
#include <math.h>

#if DRIVE_LOG_ENABLE

DriveLog g_drive_log;

static uint32_t previous_log_tick = 0U;
static uint8_t control_ticks = 0U;

static int16_t to_i16(float value)
{
	if (!isfinite(value)) {
		return 0;
	}
	if (value > 32767.0f) {
		return 32767;
	}
	if (value < -32768.0f) {
		return -32768;
	}
	return (int16_t)lrintf(value);
}

void DriveLog_Init(void)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0U;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	g_drive_log.magic = DRIVE_LOG_MAGIC;
	g_drive_log.version = DRIVE_LOG_VERSION;
	g_drive_log.sample_size = (uint16_t)sizeof(DriveLogSample);
	g_drive_log.capacity = DRIVE_LOG_CAPACITY;
	g_drive_log.period_ms = DRIVE_LOG_PERIOD_MS;
	g_drive_log.core_clock_hz = SystemCoreClock;
	g_drive_log.write_count = 0U;
	g_drive_log.enable = 1U;

	previous_log_tick = HAL_GetTick();
}

void DriveLog_NoteControl(void)
{
	if (control_ticks < 255U) {
		control_ticks++;
	}
}

void DriveLog_Process(uint32_t now_ms, const Robot *robot)
{
	if ((uint32_t)(now_ms - previous_log_tick) < DRIVE_LOG_PERIOD_MS) {
		return;
	}
	/* 간격을 일정하게 유지하되, 크게 밀렸으면 지금 시각으로 다시 맞춘다. */
	previous_log_tick += DRIVE_LOG_PERIOD_MS;
	if ((uint32_t)(now_ms - previous_log_tick) >= DRIVE_LOG_PERIOD_MS) {
		previous_log_tick = now_ms;
	}

	if (g_drive_log.enable == 0U) {
		control_ticks = 0U;
		return;
	}

	const uint32_t n = g_drive_log.write_count;
	DriveLogSample *s = &g_drive_log.samples[n % DRIVE_LOG_CAPACITY];
	/* 기록 형식 v1(2바퀴)은 그대로 두고 뒤 바퀴(구 차체와 같은 핀)를 기록한다.
	 * 4바퀴 기록은 메카넘 제어 단계에서 형식 v2와 상위 도구를 함께 바꾼다. */
	const Motor *left = robot->wheels[WHEEL_RL];
	const Motor *right = robot->wheels[WHEEL_RR];

	s->seq = n;
	s->cycles = DWT->CYCCNT;
	s->encoder_left = __HAL_TIM_GET_COUNTER(left->config.encoder_timer);
	s->encoder_right = __HAL_TIM_GET_COUNTER(right->config.encoder_timer);
	s->duty_left_x100 = to_i16((float)left->state.direction * left->state.duty_percent * 100.0f);
	s->duty_right_x100 = to_i16((float)right->state.direction * right->state.duty_percent * 100.0f);
	s->speed_left_x10 = to_i16(left->state.speed_mm_s * 10.0f);
	s->speed_right_x10 = to_i16(right->state.speed_mm_s * 10.0f);
	s->target_left_x10 = to_i16(left->state.control_target_speed_mm_s * 10.0f);
	s->target_right_x10 = to_i16(right->state.control_target_speed_mm_s * 10.0f);
	s->gz_mrad_s = to_i16(g_imu.gz * 1000.0f);
	s->heading_corr_mrad_s = to_i16(robot->hold.correction_rad_s * 1000.0f);
	s->imu_count = (uint16_t)g_imu.gyro_count;
	s->control_ticks = control_ticks;
	s->flags = (uint8_t)(((robot->hold.active != 0U) ? 0x01U : 0x00U)
		| ((g_imu.online != 0U) ? 0x02U : 0x00U));
	control_ticks = 0U;

	/* 칸을 다 쓴 다음에 개수를 올린다 (읽는 쪽이 덜 쓴 칸을 보지 않게). */
	__DMB();
	g_drive_log.write_count = n + 1U;
}

#else

void DriveLog_Init(void) {}
void DriveLog_NoteControl(void) {}
void DriveLog_Process(uint32_t now_ms, const Robot *robot)
{
	(void)now_ms;
	(void)robot;
}

#endif
