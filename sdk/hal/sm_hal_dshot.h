/*
 * sm_hal_dshot.h
 *
 *  Xuat khung DShot 16 bit ra toi da 4 kenh cua 1 timer bang DMA burst
 *  (moi update event, DMA ghi CCR1..CCR4 qua TIMx_DMAR).
 *  HAL chi serial hoa bit. Dong goi throttle + CRC nam o services/esc_dshot.
 *
 *  Dung chung timer voi sm_hal_pwm: KHONG init ca 2 tren cung 1 timer.
 */

#ifndef SDK_HAL_SM_HAL_DSHOT_H_
#define SDK_HAL_SM_HAL_DSHOT_H_
#include "sm_types.h"
#include "sm_hal_pwm.h"		/* dung lai enum PWM_CHANNEL */

#define SM_HAL_DSHOT_CHANNEL_MAX	4

typedef void sm_hal_dshot_t;

typedef enum {
	SM_HAL_DSHOT_150 = 150000,
	SM_HAL_DSHOT_300 = 300000,
	SM_HAL_DSHOT_600 = 600000,
} SM_HAL_DSHOT_RATE;

/* tim_clock_hz: clock vao counter (TIM2 tren F401 @84 MHz = 84000000) */
sm_hal_dshot_t* sm_hal_dshot_init(void* tim_handle, uint32_t tim_clock_hz, SM_HAL_DSHOT_RATE rate);
int32_t sm_hal_dshot_deinit(sm_hal_dshot_t* _this);

int32_t sm_hal_dshot_add_channel(sm_hal_dshot_t* _this, PWM_CHANNEL channel);

int32_t sm_hal_dshot_start(sm_hal_dshot_t* _this);
int32_t sm_hal_dshot_stop(sm_hal_dshot_t* _this);

/* frame[ch - PWM_CHANNEL_1] = khung 16 bit (da co CRC) cua kenh TIM ch.
 * Kenh chua add: bo qua, giu muc thap.
 * Tra -2 neu khung truoc chua phat xong (khong ghi de buffer dang DMA). */
int32_t sm_hal_dshot_write(sm_hal_dshot_t* _this, const uint16_t frame[SM_HAL_DSHOT_CHANNEL_MAX]);

bool sm_hal_dshot_is_busy(sm_hal_dshot_t* _this);

#endif /* SDK_HAL_SM_HAL_DSHOT_H_ */
