/*
 * main_app.c
 *
 *  Created on: Nov 11, 2026
 *      Author: vanlo
 */
#include "i2c.h"

#include "main_app.h"

#include "sm_flash_config.h"
#include "app_bsp.h"

/* ESC: 400 Hz (chu ky 2500 us), 1000..2000 us. O 500 Hz chu ky chi 2000 us
 * nen xung 2000 us = duty 100%, ESC khong doc duoc -> init se bao loi. */
/* Thu tu motor cua motor_mix -> kenh TIM2 theo day noi thuc te:
 *   motor[0] FL (truoc trai, CW)  -> CH4 PA3
 *   motor[1] FR (truoc phai, CCW) -> CH3 PA2
 *   motor[2] RR (sau phai, CW)    -> CH1 PA5
 *   motor[3] RL (sau trai, CCW)   -> CH2 PB3 */
#if !SM_BSP_MOTOR_DSHOT
static const sm_motor_output_cfg_t g_motor_out_cfg = {
		.pwm = NULL,			/* gan trong main_app_drive_init */
		.channel = { PWM_CHANNEL_4, PWM_CHANNEL_3, PWM_CHANNEL_1, PWM_CHANNEL_2 },
		.freq_hz = 400,
		.us_min = 1000.0f,
		.us_max = 2000.0f,
		.mode = MOTOR_OUTPUT_MODE_ESC_US,
};
#else
/* DShot600: cung thu tu motor -> kenh TIM2 nhu PWM o tren */
static const sm_esc_dshot_cfg_t g_esc_dshot_cfg = {
		.dshot = NULL,			/* gan trong main_app_drive_init */
		.channel = { PWM_CHANNEL_4, PWM_CHANNEL_3, PWM_CHANNEL_1, PWM_CHANNEL_2 },
};
#endif
_Static_assert(ESC_DSHOT_NUM == MOTOR_OUTPUT_NUM, "so motor DShot va PWM phai bang nhau");

static main_app_t g_main_app = {

		.m_attitude = NULL,
		.m_drive = {
				.m_mpu = NULL,
		},
		.m_storage = {
				.m_mpu_storage = NULL,
		},
		.m_motor_run = 0,
};

main_app_t* main_app = NULL;
static int32_t main_app_storage_init(main_app_t* _this){
	if( !_this) return -1;
	sm_storage_config_t* storage = NULL;
	sm_hal_flash_t* flash = sm_bsp_get_flash();
	storage = sm_storage_create(flash, FLASH_MPU_OFFSET_CONFIG, sizeof(mpu6050_data_t));
	if(!storage) return -1;
	_this->m_storage.m_mpu_storage = storage;
	return 0;
}
static int32_t main_app_load_config(main_app_t* _this){
	if( !_this) return -1;
	if(_this->m_storage.m_mpu_storage){
		if (_this->m_storage.m_mpu_storage->m_base.m_proc->load(&_this->m_storage.m_mpu_storage->m_base,
				&_this->m_config.m_mpu_config) < 0) {
			if (mpu_6050_calibrate(_this->m_drive.m_mpu, &_this->m_config.m_mpu_config) >= 0){

				_this->m_storage.m_mpu_storage->m_base.m_proc->store(&_this->m_storage.m_mpu_storage->m_base,
								&_this->m_config.m_mpu_config);
			}
		}
		mpu_6050_set_offset(_this->m_drive.m_mpu, _this->m_config.m_mpu_config);
	}
	return 0;
}
static int32_t main_app_drive_init(main_app_t* _this){

	sm_hal_i2c_t *i2c = sm_bsp_get_mpu_i2c();
	mpu_6050_t*mpu = mpu_6050_init(i2c);
	if(!mpu || !_this) return -1;
	_this->m_drive.m_mpu = mpu;
	mpu_6050_set_power_ctrl(mpu, 1);
	mpu_6050_set_gyro_config(mpu,GYRO_CONFIG_1000_DEG_S);
	mpu_6050_set_accel_config(mpu,ACCEL_CONFIG_8_G);

#if SM_BSP_MOTOR_DSHOT
	sm_esc_dshot_cfg_t esc_cfg = g_esc_dshot_cfg;
	esc_cfg.dshot = sm_bsp_get_dshot2();
	_this->m_drive.m_esc_dshot = sm_esc_dshot_init(&esc_cfg);
	if(!_this->m_drive.m_esc_dshot) return -1;
#else
	_this->m_drive.m_pwm_channel2 = sm_bsp_get_pwm2();

	sm_motor_output_cfg_t out_cfg = g_motor_out_cfg;
	out_cfg.pwm = _this->m_drive.m_pwm_channel2;
	_this->m_drive.m_motor_out = sm_motor_output_init(&out_cfg);
	if(!_this->m_drive.m_motor_out) return -1;
#endif
	return 0;
}

static int32_t main_app_attitude_init(main_app_t* _this){

	sm_attitude_t*attitude = sm_attitude_est_init(_this->m_drive.m_mpu);
	if(!attitude || !_this) return -1;
	_this->m_attitude  = attitude;
	return 0;
}

static uint8_t last_sw = 0;
static void sm_remote_frame_callback(const sm_remote_ctrl_t *ctrl, void *arg){


	if(!ctrl || !arg) return;
	main_app_t* _this = (main_app_t*) arg;
	/* Chi toggle co arm. Xuat PWM do flightTask lam (500 Hz). */
	if(ctrl->sw && !last_sw) {

		_this->m_motor_run = !_this->m_motor_run;
	}
	last_sw = ctrl->sw;
}

static int32_t main_app_remote_init(main_app_t* _this){

	sm_hal_uart_t* uart_remote = sm_bsp_get_uart1();
	sm_remote_t*remote = sm_remote_init(uart_remote,1000);
	if(!remote || !_this) return -1;
	_this->m_remote  = remote;
	sm_remote_set_frame_callback(remote, sm_remote_frame_callback, _this);
	sm_remote_start(remote);
	return 0;
}

main_app_t* main_app_init(void){

	main_app = &g_main_app;
	if(main_app_drive_init(main_app) < 0){
		return NULL;
	}
	main_app_storage_init(main_app);

	if(main_app_load_config(main_app) < 0){
		return NULL;
	}
	if(main_app_attitude_init(main_app) < 0){
		return NULL;
	}
	if(main_app_remote_init(main_app) < 0){
		return NULL;
	}
	return main_app;
}

int32_t main_app_motor_write(main_app_t* _this, const float m[MOTOR_OUTPUT_NUM]){

	if(!_this) return -1;
#if SM_BSP_MOTOR_DSHOT
	return sm_esc_dshot_write(_this->m_drive.m_esc_dshot, m);
#else
	return sm_motor_output_write(_this->m_drive.m_motor_out, m);
#endif
}

int32_t main_app_motor_stop(main_app_t* _this){

	if(!_this) return -1;
#if SM_BSP_MOTOR_DSHOT
	return sm_esc_dshot_stop(_this->m_drive.m_esc_dshot);
#else
	return sm_motor_output_stop(_this->m_drive.m_motor_out);
#endif
}
