/*
 * app_bsp.c
 *
 *  Created on: Nov 17, 2026
 *      Author: vanlo
 */

#ifndef SDK_BSP_APP_BSP_C_
#define SDK_BSP_APP_BSP_C_
#include "sm_hal.h"

/* Driver xuat motor tren TIM2 (PA5/PB3/PA2/PA3), 2 driver dung chung TIM2:
 *   1 = DShot600  (sm_hal_dshot + services/esc_dshot), ESC BLHeli_S
 *   0 = PWM 400 Hz 1000..2000 us (sm_hal_pwm + services/motor_output) */
#ifndef SM_BSP_MOTOR_DSHOT
#define SM_BSP_MOTOR_DSHOT		1
#endif

void sm_bsp_init(void);

sm_hal_io_t * sm_bsp_get_io_led(void);
sm_hal_i2c_t * sm_bsp_get_mpu_i2c(void);
sm_hal_flash_t * sm_bsp_get_flash(void);
sm_hal_pwm_t *sm_bsp_get_pwm2(void);		/* NULL khi SM_BSP_MOTOR_DSHOT = 1 */
sm_hal_dshot_t *sm_bsp_get_dshot2(void);	/* NULL khi SM_BSP_MOTOR_DSHOT = 0 */
sm_hal_uart_t *sm_bsp_get_uart1(void);
#endif /* SDK_BSP_APP_BSP_C_ */
