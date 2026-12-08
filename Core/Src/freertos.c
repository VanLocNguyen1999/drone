/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "main_app.h"
#include "app_bsp.h"
#include "motor_control.h"
#include "motor_mix.h"
#include "motor_output.h"
#define MPU_TASK_PERIOD_MS			10

sm_remote_ctrl_t remote_data = {0};
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- Flight task ---- */
#define FLIGHT_PERIOD_MS        2U          /* 500 Hz, configTICK_RATE_HZ = 1000 */
#define FLIGHT_DT               0.002f      /* motor_control chi nhan 1.5..2.5 ms */

#define FLIGHT_MAX_ANGLE_DEG    30.0f       /* stick 100 -> 30 do */
#define FLIGHT_MAX_YAW_DPS      150.0f
#define FLIGHT_THR_ACTIVE       5U          /* ga < 5% -> idle, khong chay PID */
/* Muc motor thap nhat khi da arm (0..1 -> 1000..2000 us). PHAI cao hon nguong ESC
 * ngung quay, neu khong mixer ha motor xuong duoi nguong -> motor dung -> lat.
 * Do: arm, tang ga tu tu, ghi lai muc ca 4 motor deu quay chac, cong them ~0.02. */
#define FLIGHT_THR_IDLE         0.10f
#define FLIGHT_THR_MAX          1.00f
#define FLIGHT_IMU_ERR_MAX      10U         /* loi IMU lien tiep -> disarm (20 ms) */

/* TEST: 1 = bo qua stick roll/pitch, setpoint goc = 0 (drone tu giu thang bang).
 * Ga va yaw van lay tu remote. Dat ve 0 khi muon dieu khien roll/pitch. */
#define FLIGHT_TEST_LEVEL_HOLD  1

/* CALIB ESC: 1 = FlightTask chay che do calib dai ga, KHONG bay. THAO CANH truoc.
 * Calib xong dat ve 0 va nap lai. Xem esc_calib_run() o cuoi file. */
#define FLIGHT_ESC_CALIB        0
#define ESC_CALIB_TEST_MAX      30U         /* ga toi da (%) o buoc thu sau calib */
#if FLIGHT_ESC_CALIB && SM_BSP_MOTOR_DSHOT
#error "DShot khong can calib dai ga: dat FLIGHT_ESC_CALIB = 0 (hoac SM_BSP_MOTOR_DSHOT = 0)"
#endif

/* Dau stick -> quy uoc cua motor_mix (MPU truc X huong mui, Z huong len):
 * roll+ = nghieng phai, pitch+ = cui dau, yaw+ = quay trai (CCW).
 * Doi dau o day neu stick bi nguoc. */
#define RC_ROLL_SIGN            ( 1.0f)
#define RC_PITCH_SIGN           ( 1.0f)
#define RC_YAW_SIGN             (-1.0f)     /* stick phai = quay phai = gz am */

/* Cau hinh ESC/PWM (tan so, us, thu tu kenh) nam trong main_app.c: g_motor_out_cfg */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
typedef enum {
	ESC_CALIB_OFF = 0,
	ESC_CALIB_MAX,          /* xuat 2000 us, cho cam pin ESC + bip nhan max */
	ESC_CALIB_MIN,          /* xuat 1000 us, cho bip nhan min */
	ESC_CALIB_TEST,         /* xong: ga theo stick, gioi han ESC_CALIB_TEST_MAX */
} esc_calib_state_t;

volatile esc_calib_state_t g_esc_calib_state = ESC_CALIB_OFF;   /* xem tren Live Expressions */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for remoteTask */
osThreadId_t remoteTaskHandle;
const osThreadAttr_t remoteTask_attributes = {
  .name = "remoteTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for FlightTask */
osThreadId_t FlightTaskHandle;
const osThreadAttr_t FlightTask_attributes = {
  .name = "FlightTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
#if FLIGHT_ESC_CALIB
static void esc_calib_run(sm_motor_output_t *out, sm_remote_t *remote);
#endif

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartRemoteTask(void *argument);
void StartFlightTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of remoteTask */
  remoteTaskHandle = osThreadNew(StartRemoteTask, NULL, &remoteTask_attributes);

  /* creation of FlightTask */
  FlightTaskHandle = osThreadNew(StartFlightTask, NULL, &FlightTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(100);
//	  main_app_t* app = main_app;
//	  sm_remote_read(app->m_remote, &remote_data);
//	  sm_hal_pwm_set_duty(app->m_drive.m_pwm_channel2,PWM_CHANNEL_2,remote_data.throttle*0.01f);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartRemoteTask */
/**
* @brief Function implementing the remoteTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRemoteTask */
void StartRemoteTask(void *argument)
{
  /* USER CODE BEGIN StartRemoteTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
    main_app_t* app = main_app;
    sm_remote_read(app->m_remote, &remote_data);
  }
  /* USER CODE END StartRemoteTask */
}

/* USER CODE BEGIN Header_StartFlightTask */
/**
* @brief Function implementing the FlightTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartFlightTask */
void StartFlightTask(void *argument)
{
  /* USER CODE BEGIN StartFlightTask */
	main_app_t *app = main_app;
#if FLIGHT_ESC_CALIB
	esc_calib_run(app->m_drive.m_motor_out, app->m_remote);    /* khong return */
#endif
	sm_motor_control_t *ctrl = sm_motor_control_init();
	sm_attitude_angle_t att = {0};
	sm_remote_ctrl_t rc;
	sm_motor_control_sp_t sp;
	sm_motor_control_output_t ref;
	sm_mixer_input_t mix_in;
	sm_mixer_output_t mix_out;
	float m[MOTOR_COUNT] = {0};
	uint32_t imu_err = 0;
	uint8_t was_armed = 0;

	main_app_motor_stop(app);			/* ESC arm: PWM 1000 us / DShot 0 */

	uint32_t next_tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	next_tick += FLIGHT_PERIOD_MS;

	/* 1. IMU: doc MPU + cap nhat quaternion (I2C 400 kHz ~0.4 ms).
	 *    Loi le 1-2 lan thi dung lai goc cu, loi lien tiep moi disarm. */
	if (sm_attitude_est_update(app->m_attitude) == 0
			&& sm_attitude_est_get_angle(app->m_attitude, &att) == 0)
		imu_err = 0;
	else if (imu_err < FLIGHT_IMU_ERR_MAX)
		imu_err++;
	uint8_t imu_ok = (imu_err < FLIGHT_IMU_ERR_MAX);

	/* 2. Remote: tra -1 va xoa ve 0 khi mat link/timeout */
	uint8_t rc_ok = (sm_remote_read(app->m_remote, &rc) == 0);

	/* 3. Arm/disarm an toan */
	if (!rc_ok || !imu_ok || !ctrl)
		app->m_motor_run = 0;			/* mat link: bat buoc an nut arm lai */
	if (app->m_motor_run && !was_armed && rc.throttle >= FLIGHT_THR_ACTIVE)
		app->m_motor_run = 0;			/* chi cho arm khi ga dang o thap */
	uint8_t armed = app->m_motor_run;
	was_armed = armed;

	if (!armed) {
		sm_motor_control_reset(ctrl);
		main_app_motor_stop(app);
	}
	else if (rc.throttle < FLIGHT_THR_ACTIVE) {
		/* Dang nam tren dat: chi idle, khong de I tich luy */
		sm_motor_control_reset(ctrl);
		for (uint32_t i = 0; i < MOTOR_COUNT; i++) m[i] = FLIGHT_THR_IDLE;
		main_app_motor_write(app, m);
	}
	else {
		/* 4. Setpoint tu stick */
#if FLIGHT_TEST_LEVEL_HOLD
		sp.roll_set     = 0.0f;
		sp.pitch_set    = 0.0f;
#else
		sp.roll_set     = RC_ROLL_SIGN  * rc.roll  * (FLIGHT_MAX_ANGLE_DEG / 100.0f);
		sp.pitch_set    = RC_PITCH_SIGN * rc.pitch * (FLIGHT_MAX_ANGLE_DEG / 100.0f);
#endif
		sp.yaw_rate_set = RC_YAW_SIGN   * rc.yaw   * (FLIGHT_MAX_YAW_DPS   / 100.0f);

		/* 5. Vong ngoai (goc, 100 Hz) + vong trong (rate, 500 Hz) */
		mix_in.throttle = rc.throttle * 0.01f;
		if (sm_motor_control_update(ctrl, &att, &sp, FLIGHT_DT, &ref) == 0) {
			mix_in.roll  = ref.roll;
			mix_in.pitch = ref.pitch;
			mix_in.yaw   = ref.yaw;
		} else {
			/* Timing/du lieu loi: giu throttle, bo hieu chinh chu ky nay */
			mix_in.roll = mix_in.pitch = mix_in.yaw = 0.0f;
		}

		/* 6. Mixer -> output */
		/* Giu do chenh giua cac motor, khong motor nao xuong duoi idle */
		sm_motor_mixer_update_limited(&mix_in, FLIGHT_THR_IDLE, FLIGHT_THR_MAX, &mix_out);
		for (uint32_t i = 0; i < MOTOR_COUNT; i++)
			m[i] = mix_out.motor[i];
		main_app_motor_write(app, m);
	}

	osDelayUntil(next_tick);
  }
  /* USER CODE END StartFlightTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
#if FLIGHT_ESC_CALIB
/*
 * Quy trinh (THAO CANH):
 *  1. Cap nguon STM32 truoc (USB/ST-Link), CHUA cam pin ESC.
 *     -> 4 kenh xuat 2000 us (g_esc_calib_state = ESC_CALIB_MAX).
 *  2. Cam pin ESC. Cho nhac khoi dong + bip nhan max (thuong 2 tieng).
 *  3. Bam sw -> 1000 us (ESC_CALIB_MIN). ESC bip nhan min -> xong.
 *  4. Bam sw lan nua -> ESC_CALIB_TEST: keo ga len de so 4 motor co quay deu
 *     khong (ca 4 nhan CUNG 1 lenh). Ga bi gioi han ESC_CALIB_TEST_MAX.
 *     Chi cho ga khi stick ga da ve thap; mat link -> ve 1000 us.
 *  5. Rut pin, dat FLIGHT_ESC_CALIB 0, nap lai firmware bay.
 */
static void esc_calib_run(sm_motor_output_t *out, sm_remote_t *remote)
{
	const float m_max[MOTOR_COUNT] = { 1.0f, 1.0f, 1.0f, 1.0f };
	float m[MOTOR_COUNT] = { 0 };
	sm_remote_ctrl_t rc = { 0 };
	uint8_t last_sw = 1;            /* nut dang giu luc khoi dong khong tinh la 1 lan bam */
	uint8_t test_thr_ok = 0;

	g_esc_calib_state = ESC_CALIB_MAX;
	sm_motor_output_write(out, m_max);

	uint32_t next_tick = osKernelGetTickCount();
	for (;;)
	{
		next_tick += FLIGHT_PERIOD_MS;

		uint8_t rc_ok = (sm_remote_read(remote, &rc) == 0);
		uint8_t sw = rc_ok ? (rc.sw & SM_REMOTE_SW_MASK) : 0;
		uint8_t pressed = (sw && !last_sw);
		last_sw = rc_ok ? sw : 1;   /* mat link: chan, tranh bam ao khi link ve */

		switch (g_esc_calib_state) {
		case ESC_CALIB_MAX:
			sm_motor_output_write(out, m_max);
			if (pressed) {
				g_esc_calib_state = ESC_CALIB_MIN;
				sm_motor_output_stop(out);
			}
			break;

		case ESC_CALIB_MIN:
			sm_motor_output_stop(out);
			if (pressed) {
				g_esc_calib_state = ESC_CALIB_TEST;
				test_thr_ok = 0;
			}
			break;

		case ESC_CALIB_TEST:
		default:
			if (!rc_ok) {
				test_thr_ok = 0;            /* mat link: dung, phai ha ga moi chay lai */
				sm_motor_output_stop(out);
				break;
			}
			if (rc.throttle < FLIGHT_THR_ACTIVE)
				test_thr_ok = 1;
			if (test_thr_ok) {
				uint32_t thr = (rc.throttle > ESC_CALIB_TEST_MAX) ? ESC_CALIB_TEST_MAX : rc.throttle;
				for (uint32_t i = 0; i < MOTOR_COUNT; i++) m[i] = thr * 0.01f;
				sm_motor_output_write(out, m);
			} else {
				sm_motor_output_stop(out);
			}
			break;
		}

		osDelayUntil(next_tick);
	}
}
#endif

/* USER CODE END Application */

