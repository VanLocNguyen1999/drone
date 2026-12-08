/*
 * main_app.h
 *
 *  Created on: Nov 11, 2026
 *      Author: vanlo
 */

#ifndef SDK_APP_MAIN_APP_H_
#define SDK_APP_MAIN_APP_H_
#include "sm_hal.h"

#include "mpu_6050.h"
#include "attitude.h"
#include "sm_remote.h"
#include "motor_output.h"
#include "esc_dshot.h"

#include "sm_storage.h"

typedef struct main_app {


	sm_attitude_t* m_attitude;
	sm_remote_t* m_remote;
	struct {

		mpu_6050_t* m_mpu;

		sm_hal_pwm_t* m_pwm_channel2;
		sm_motor_output_t* m_motor_out;	/* NULL khi dung DShot */
		sm_esc_dshot_t* m_esc_dshot;		/* NULL khi dung PWM */
	}m_drive;

	struct {

		mpu6050_data_t m_mpu_config;
	}m_config;

	struct {

		sm_storage_config_t* m_mpu_storage;
	}m_storage;

	volatile bool m_motor_run;	/* toggle trong ngat UART, flightTask doc/xoa */
}main_app_t;

main_app_t* main_app_init(void);

/* Xuat lenh motor 0..1 qua driver dang chon (SM_BSP_MOTOR_DSHOT trong app_bsp.h).
 * m = 0 -> dung motor (PWM 1000 us / DShot 0). */
int32_t main_app_motor_write(main_app_t* _this, const float m[MOTOR_OUTPUT_NUM]);
int32_t main_app_motor_stop(main_app_t* _this);

extern main_app_t* main_app;
#endif /* SDK_APP_MAIN_APP_H_ */
