/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "motor_control.h"
#include "robot_control.h"
#include "imu_app.h"
#include "drive_log.h"

#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define COMMAND_TIMEOUT_MS 500U
/* 2026-11-23 바닥 30 cm 왕복 10 ms 고속 기록 비교: 100 ms -> 20 ms(속도는 5주기 = 100 ms 평균)에서
 * Kp 0.3을 써도 2.7 Hz 진동이 없고 바퀴 속도 출렁임 σ 약 60% 감소 (tools/logs/drive_log/pid_2239). */
#define CONTROL_PERIOD_MS 20U
/* robot.control_period_ms(RAM 설정) 허용 범위. 벗어나면 CONTROL_PERIOD_MS를 쓴다. */
#define CONTROL_PERIOD_MIN_MS 10U
#define CONTROL_PERIOD_MAX_MS 200U
/* ROS2 odom/TF 주기. SLAM·Nav2를 위해 1000 ms에서 100 ms(10 Hz)로 변경 */
#define TELEMETRY_PERIOD_MS 100U
/* 이 시간보다 오래된 IMU 값은 telemetry에 넣지 않는다(IS=0). */
#define IMU_MAX_AGE_MS 100U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim12;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/* 2026-11-25 4륜 메카넘 차체 (알루미늄 섀시). 역할별로 헤더 핀이 붙도록 배치 (README 핀 표).
 *   바퀴   PWM (20 kHz)          DIR          엔코더 A / B
 *   뒤왼   TIM8 CH3 PC8 CN10-2   PC0 CN7-38   TIM2 PA0/PA1 CN7-28/30 (32비트)
 *   뒤오   TIM8 CH4 PC9 CN10-1   PC1 CN7-36   TIM3 PA6/PA7 CN10-13/15
 *   앞왼   TIM12 CH1 PB14 CN10-28 PC2 CN7-35  TIM1 PA8/PA9 CN10-23/21
 *   앞오   TIM12 CH2 PB15 CN10-26 PC3 CN7-37  TIM4 PB6/PB7 CN10-17 / CN7-21
 * 바퀴 둘레·CPR·피드포워드는 구 차체 값을 임시로 둔다. 메카넘 휠·새 차체에서 다시 측정해야 한다.
 * encoder_sign·DIR 극성은 바퀴를 띄우고 전진 명령 시 네 바퀴가 앞으로 돌고 속도가 +인지 확인. */

/* 구 차체 피드포워드 기울기 (고정 듀티 시험 9~14%, duty = offset + 0.097 v) */
#define WHEEL_FF_SLOPE 0.130f /* 구 바퀴 0.097 × 338.1/251.3 환산, 실측 전 */

Motor motor_rl = {
	.config = {
		.encoder_timer = &htim2,
		.pwm_timer = &htim8,
		.pwm_channel = TIM_CHANNEL_3,

		.dir_port = RL_DIR_GPIO_Port,
		.dir_pin = RL_DIR_Pin,

		.encoder_bits = 32U,
		.encoder_sign = 1,

		/* 구 차체 값 (2026-11-23 LiDAR 스캔 매칭 보정, 고무 바퀴). 메카넘 휠에서 재측정 필요 */
		.counts_per_turn = 2473.5f, /* 2026-11-25 손 10바퀴 실측 */
		.wheel_circumference_mm = 251.3f, /* 메카넘 Ø80 도면 공칭값, 바닥 보정 전 */

		/* 구 차체 값 (2026-11-23 10 ms 고속 기록). 새 차체 무게·메카넘 롤러 저항으로 달라진다 */
		.ff_offset_percent = 9.2f,
		.ff_slope_percent_per_mm_s = WHEEL_FF_SLOPE,

		/* 5 x 20 ms = 최근 100 ms 엔코더 변화로 속도 계산 */
		.speed_window = 5U
	}
};

Motor motor_rr = {
	.config = {
		.encoder_timer = &htim3,
		.pwm_timer = &htim8,
		.pwm_channel = TIM_CHANNEL_4,

		.dir_port = RR_DIR_GPIO_Port,
		.dir_pin = RR_DIR_Pin,

		.encoder_bits = 16U,
		.encoder_sign = 1,

		.counts_per_turn = 2474.4f, /* 2026-11-25 손 10바퀴 실측 */
		.wheel_circumference_mm = 251.3f, /* 메카넘 Ø80 도면 공칭값, 바닥 보정 전 */

		.ff_offset_percent = 11.1f,
		.ff_slope_percent_per_mm_s = WHEEL_FF_SLOPE,

		.speed_window = 5U
	}
};

/* 앞 바퀴: 같은 JGB37-520 모터로 가정. 공칭 CPR 11 PPR x 4 x 56 = 2464,
 * 둘레·피드포워드는 뒤 바퀴 평균을 임시로 쓴다. */
Motor motor_fl = {
	.config = {
		.encoder_timer = &htim1,
		.pwm_timer = &htim12,
		.pwm_channel = TIM_CHANNEL_1,

		.dir_port = FL_DIR_GPIO_Port,
		.dir_pin = FL_DIR_Pin,

		.encoder_bits = 16U,
		.encoder_sign = 1,

		.counts_per_turn = 2475.5f, /* 2026-11-25 손 10바퀴 실측 */
		.wheel_circumference_mm = 251.3f, /* 메카넘 Ø80 도면 공칭값, 바닥 보정 전 */

		.ff_offset_percent = 10.0f,
		.ff_slope_percent_per_mm_s = WHEEL_FF_SLOPE,

		.speed_window = 5U
	}
};

Motor motor_fr = {
	.config = {
		.encoder_timer = &htim4,
		.pwm_timer = &htim12,
		.pwm_channel = TIM_CHANNEL_2,

		.dir_port = FR_DIR_GPIO_Port,
		.dir_pin = FR_DIR_Pin,

		.encoder_bits = 16U,
		.encoder_sign = 1,

		.counts_per_turn = 2473.3f, /* 2026-11-25 손 10바퀴 실측 */
		.wheel_circumference_mm = 251.3f, /* 메카넘 Ø80 도면 공칭값, 바닥 보정 전 */

		.ff_offset_percent = 10.0f,
		.ff_slope_percent_per_mm_s = WHEEL_FF_SLOPE,

		.speed_window = 5U
	}
};

Robot robot = {
	.wheels = {
		[WHEEL_FL] = &motor_fl,
		[WHEEL_FR] = &motor_fr,
		[WHEEL_RL] = &motor_rl,
		[WHEEL_RR] = &motor_rr
	},
	.wheel_track_mm = WHEEL_TRACK_MM,
	.wheel_base_mm = WHEEL_BASE_MM,
	.vy_sign = 1.0f,
	.heading = {
		.kp_encoder = HEADING_KP,
		.kp_imu = HEADING_KP_IMU,
		.ki = HEADING_KI,
		.max_corr_rad_s = HEADING_MAX_CORR_RAD_S
	},
	.control_period_ms = CONTROL_PERIOD_MS
};
float linear_speed_mm_s = 0.0f;
float side_speed_mm_s = 0.0f;     /* 메카넘 옆 이동, 왼쪽 + */
float angular_speed_rad_s = 0.0f;

/* 기본 odom 필드 + IMU 필드 한 줄 (최대 약 170자) */
static char uart_message[224];
static uint32_t telemetry_seq = 0U;
static volatile uint8_t uart_tx_busy = 0U;

HAL_StatusTypeDef uart_tx_status = HAL_OK;

#define UART_RX_BUFFER_SIZE 64U

static uint8_t uart_rx_byte;
static uint8_t uart_rx_buffer[UART_RX_BUFFER_SIZE];

static volatile uint16_t uart_rx_head = 0U;
static volatile uint16_t uart_rx_tail = 0U;

static volatile uint8_t uart_rx_overflow = 0U;

HAL_StatusTypeDef uart_rx_status = HAL_OK;

static char uart_line[64];
static uint16_t uart_line_length = 0U;
static uint8_t uart_line_ready = 0U;
static uint8_t uart_discard_line = 0U;

static uint32_t last_command_tick = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM12_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
	if (huart->Instance == USART2) {
		uart_tx_busy = 0U;
	}
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	if (huart->Instance == USART2) {
		const uint16_t next_head =
			(uart_rx_head + 1U) % UART_RX_BUFFER_SIZE;

		if (next_head != uart_rx_tail) {
			/* 문자를 저장한 뒤 저장 위치를 공개합니다. */
			uart_rx_buffer[uart_rx_head] = uart_rx_byte;
			uart_rx_head = next_head;
		}
		else {
			/* 해석이나 모터 제어는 하지 않고 상태만 표시합니다. */
			uart_rx_overflow = 1U;
		}

		/* 다음 문자도 받도록 다시 요청합니다. */
		uart_rx_status = HAL_UART_Receive_IT(
			&huart2,
			&uart_rx_byte,
			1U
		);
	}
}

static void UART_ReceiveTask(void)
{
    /* 완성된 명령은 메인이 해석할 때까지 유지합니다. */
    if (uart_line_ready != 0U) {
        return;
    }

    if (uart_rx_overflow != 0U) {
        /* 넘친 버퍼를 비우는 짧은 구간만 인터럽트를 막습니다. */
        const uint32_t saved_primask = __get_PRIMASK();
        __disable_irq();

        uart_rx_tail = uart_rx_head;
        uart_rx_overflow = 0U;

        __set_PRIMASK(saved_primask);

        uart_line_length = 0U;
        uart_discard_line = 1U;
    }

    /* 한 번의 호출에서 처리량을 제한해 모터 제어로 돌아갑니다. */
    for (uint16_t i = 0U; i < UART_RX_BUFFER_SIZE; i++) {
        if (uart_rx_tail == uart_rx_head) {
            break;
        }

        const uint8_t received = uart_rx_buffer[uart_rx_tail];

        uart_rx_tail =
            (uart_rx_tail + 1U) % UART_RX_BUFFER_SIZE;

        if (received == '\n') {
            if (uart_discard_line == 0U &&
                uart_line_length > 0U) {

                uart_line[uart_line_length] = '\0';
                uart_line_length = 0U;
                uart_line_ready = 1U;
                return;
            }

            uart_line_length = 0U;
            uart_discard_line = 0U;
        }
        else if (received == '\r') {
            /* CRLF 줄바꿈의 CR은 제외합니다. */
        }
        else if (uart_discard_line == 0U) {
            if (received >= 32U && received <= 126U &&
                uart_line_length < sizeof(uart_line) - 1U) {

                uart_line[uart_line_length++] = (char)received;
            }
            else {
                /* 잘린 명령을 적용하지 않도록 줄 전체를 버립니다. */
                uart_line_length = 0U;
                uart_discard_line = 1U;
            }
        }
    }
}

static void UART_ApplyCommand(void)
{
    if (strncmp(uart_line, "V=", 2U) != 0) {
        return;
    }

    char *end;
    const char *start = uart_line + 2;

    errno = 0;
    const long linear = strtol(start, &end, 10);

    if (end == start || errno == ERANGE) {
        return;
    }

    /* 형식: "V=<mm/s> W=<mrad/s>" (기존) 또는 "V=<mm/s> VY=<mm/s> W=<mrad/s>" (메카넘) */
    long side = 0L;
    if (strncmp(end, " VY=", 4U) == 0) {
        start = end + 4;
        errno = 0;
        side = strtol(start, &end, 10);
        if (end == start || errno == ERANGE) {
            return;
        }
    }

    if (strncmp(end, " W=", 3U) != 0) {
        return;
    }

    start = end + 3;

    errno = 0;
    const long angular = strtol(start, &end, 10);

    if (end == start || errno == ERANGE || *end != '\0') {
        return;
    }

    /* 이번 명령 인터페이스의 허용 범위입니다. */
    if (linear < -200L || linear > 200L ||
        side < -200L || side > 200L ||
        angular < -2000L || angular > 2000L) {
        return;
    }

    /* 모든 값이 정상일 때만 함께 적용합니다. */
    linear_speed_mm_s = (float)linear;
    side_speed_mm_s = (float)side;
    angular_speed_rad_s = (float)angular / 1000.0f;

    last_command_tick = HAL_GetTick();
}

/*
 * ROS2로 보내는 telemetry 한 줄을 만든다.
 *   L=<mm/s> R=<mm/s> X=<mm> Y=<mm> A=<mrad> T=<ms> N=<seq> H=<mrad/s> VY=<mm/s> IS=<0|1>
 *   IS=1이면 뒤에 QX QY QZ QW(쿼터니언 x10000), GX GY GZ(mrad/s), QA GA(정확도 0~3)를 붙인다.
 * IMU 값은 센서 자체 축 기준이다.
 */
static int Telemetry_Format(uint32_t now)
{
	int length = snprintf(
		uart_message,
		sizeof(uart_message),
		"L=%ld R=%ld X=%ld Y=%ld A=%ld T=%lu N=%lu H=%ld VY=%ld",
		/* 같은 쪽 앞뒤 바퀴 평균 (ROS 계약 L/R 유지). 메카넘에서 L = vx - k w, R = vx + k w 이므로
		 * 옆 이동 성분은 상쇄된다. ROS wheel_track_m = WHEEL_TRACK_MM + WHEEL_BASE_MM 이어야 한다. */
		(long)(0.5f * (motor_fl.state.speed_mm_s + motor_rl.state.speed_mm_s)),
		(long)(0.5f * (motor_fr.state.speed_mm_s + motor_rr.state.speed_mm_s)),
		(long)robot.state.x_mm,
		(long)robot.state.y_mm,
		(long)(robot.state.yaw_rad * 1000.0f),
		(unsigned long)now,
		(unsigned long)telemetry_seq,
		/* 방향 유지 보정 각속도 mrad/s, 직진 보정 중이 아니면 0 */
		(long)lroundf(robot.hold.correction_rad_s * 1000.0f),
		/* 로봇 옆(왼쪽 +) 속도 mm/s, 바퀴 4개 평균 속도로 계산 */
		(long)lroundf(robot.state.vy_mm_s)
	);

	if (length <= 0 || (size_t)length >= sizeof(uart_message)) {
		return -1;
	}

	int added;

	if (ImuApp_IsFresh(IMU_MAX_AGE_MS) != 0U) {
		added = snprintf(
			uart_message + length,
			sizeof(uart_message) - (size_t)length,
			" IS=1 QX=%ld QY=%ld QZ=%ld QW=%ld GX=%ld GY=%ld GZ=%ld QA=%u GA=%u\r\n",
			(long)lroundf(g_imu.qx * 10000.0f),
			(long)lroundf(g_imu.qy * 10000.0f),
			(long)lroundf(g_imu.qz * 10000.0f),
			(long)lroundf(g_imu.qw * 10000.0f),
			(long)lroundf(g_imu.gx * 1000.0f),
			(long)lroundf(g_imu.gy * 1000.0f),
			(long)lroundf(g_imu.gz * 1000.0f),
			(unsigned)g_imu.rotation_status,
			(unsigned)g_imu.gyro_status
		);
	}
	else {
		added = snprintf(
			uart_message + length,
			sizeof(uart_message) - (size_t)length,
			" IS=0\r\n"
		);
	}

	if (added <= 0 || (size_t)(length + added) >= sizeof(uart_message)) {
		return -1;
	}

	return length + added;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	uint32_t previous_tick = 0;

	uint32_t previous_uart_tick = 0;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_TIM12_Init();
  /* USER CODE BEGIN 2 */
  /* BNO085 리셋·연결·보고서 설정. 모터가 돌기 전이므로 대기해도 안전하다.
     센서가 없거나 실패해도 모터 제어는 계속 동작한다(g_imu.online = 0). */
  ImuApp_Init(&hi2c1);

  for (uint32_t i = 0U; i < WHEEL_COUNT; i++) {
	  if (Motor_Init(robot.wheels[i]) != HAL_OK){
		  Error_Handler();
	  }
  }

  /* 떨림 분석용 고속 기록(RAM). UART telemetry와 무관하다. */
  DriveLog_Init();

  previous_tick = HAL_GetTick();

  uart_rx_status = HAL_UART_Receive_IT(
	  &huart2, &uart_rx_byte, 1U
  );

  if (uart_rx_status != HAL_OK){
	  Error_Handler();
  }
  /* USER CODE END 2 */

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  UART_ReceiveTask();

	    if (uart_line_ready != 0U) {
	        UART_ApplyCommand();

	        uart_line_ready = 0U;
	    }

	  const uint32_t now = HAL_GetTick();

	    if ((uint32_t)(now - last_command_tick) >= COMMAND_TIMEOUT_MS) {
	        linear_speed_mm_s = 0.0f;
	        side_speed_mm_s = 0.0f;
	        angular_speed_rad_s = 0.0f;
	    }


	  /* IMU 수신. 재연결(수백 ms 대기)은 정지 명령 상태에서만 허용한다. */
	  ImuApp_Process(
		  (linear_speed_mm_s == 0.0f && side_speed_mm_s == 0.0f &&
		   angular_speed_rad_s == 0.0f) ? 1U : 0U
	  );

	  /* 제어 주기는 RAM 설정값. 범위를 벗어나면 기본값을 쓴다. */
	  const uint32_t control_period_ms =
		  (robot.control_period_ms >= CONTROL_PERIOD_MIN_MS &&
		   robot.control_period_ms <= CONTROL_PERIOD_MAX_MS)
		  ? robot.control_period_ms : CONTROL_PERIOD_MS;

	  if ((uint32_t)(now - previous_tick) >= control_period_ms){
		  const uint32_t sample_dt_ms = now - previous_tick;

		  Robot_SetFeedforward(
			  &robot,
			  linear_speed_mm_s,
			  side_speed_mm_s,
			  angular_speed_rad_s
		  );

		  /* 이동 명령(V 또는 VY)이고 W=0일 때만 방향 유지 보정을 더한다. */
		  const float angular_command = Robot_HeadingHold(
			  &robot,
			  linear_speed_mm_s,
			  side_speed_mm_s,
			  angular_speed_rad_s,
			  ImuApp_IsFresh(IMU_MAX_AGE_MS),
			  g_imu.yaw_rad,
			  sample_dt_ms
		  );

		  Robot_SetVelocity(
			  &robot,
			  linear_speed_mm_s,
			  side_speed_mm_s,
			  angular_command
		  );
		  // 모터 측정과 제어 수행
		  Robot_Update(&robot, sample_dt_ms);
		  DriveLog_NoteControl();

		  previous_tick = now;
	  }

	  DriveLog_Process(now, &robot);

	  if ((uint32_t)(now - previous_uart_tick) >= TELEMETRY_PERIOD_MS) {
		  previous_uart_tick = now;


		  if (uart_tx_busy == 0U){
			  const int length = Telemetry_Format(now);
			  telemetry_seq++;

			  if (length > 0){

				  uart_tx_busy = 1U;

				  uart_tx_status = HAL_UART_Transmit_IT(
					  &huart2,
					  (uint8_t *)uart_message,
					  (uint16_t)length
				  );

				  if (uart_tx_status != HAL_OK){
					  uart_tx_busy = 0U;
				  }
			  }
		  }
	  }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /* encorder_test 설정: ST-LINK MCO 8 MHz를 HSE Bypass로 시도하고,
   * 준비 실패 시 HSI로 복귀한다. 두 경로 모두 SYSCLK 84 MHz.
   * CubeMX 재생성 시 이 사용자 변경이 덮어써지므로 다시 적용해야 한다. */
  uint8_t hse_active = 0U;
  {
    RCC_OscInitTypeDef hse_probe = {0};
    hse_probe.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    hse_probe.HSEState = RCC_HSE_BYPASS;
    hse_probe.PLL.PLLState = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&hse_probe) == HAL_OK){
      hse_active = 1U;
    }
    else{
      hse_probe.HSEState = RCC_HSE_OFF;
      if (HAL_RCC_OscConfig(&hse_probe) != HAL_OK){
        Error_Handler();
      }
    }
  }

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource =
      hse_active != 0U ? RCC_PLLSOURCE_HSE : RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = hse_active != 0U ? 8U : 16U;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 4199;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief TIM12 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM12_Init(void)
{

  /* USER CODE BEGIN TIM12_Init 0 */

  /* USER CODE END TIM12_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM12_Init 1 */

  /* USER CODE END TIM12_Init 1 */
  htim12.Instance = TIM12;
  htim12.Init.Prescaler = 0;
  htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim12.Init.Period = 4199;
  htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim12, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM12_Init 2 */

  /* USER CODE END TIM12_Init 2 */
  HAL_TIM_MspPostInit(&htim12);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, RL_DIR_Pin|RR_DIR_Pin|FL_DIR_Pin|FR_DIR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(IMU_RST_GPIO_Port, IMU_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : RL_DIR_Pin RR_DIR_Pin FL_DIR_Pin FR_DIR_Pin
                           IMU_RST_Pin */
  GPIO_InitStruct.Pin = RL_DIR_Pin|RR_DIR_Pin|FL_DIR_Pin|FR_DIR_Pin
                          |IMU_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : IMU_INT_Pin */
  GPIO_InitStruct.Pin = IMU_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(IMU_INT_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	/* 모터 PWM 4채널 정지 (초기화 전이면 Instance가 비어 있어 건너뜀) */
	if (htim8.Instance == TIM8)
	{
		HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_3);
		HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_4);
	}
	if (htim12.Instance == TIM12)
	{
		HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_1);
		HAL_TIM_PWM_Stop(&htim12, TIM_CHANNEL_2);
	}
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
