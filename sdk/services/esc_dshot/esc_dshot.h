/*
 * esc_dshot.h
 *
 *  Xuat lenh motor 0..1 ra ESC bang giao thuc DShot (BLHeli_S / Bluejay / AM32).
 *  Module rieng, song song voi motor_output (PWM). Chon driver bang
 *  SM_BSP_MOTOR_DSHOT trong app_bsp.h.
 *
 *  Gia tri DShot 11 bit:
 *    0        : dung motor / disarm (ESC can nhan 0 lien tuc ~1-2 s de arm)
 *    1..47    : lenh dac biet (chi gui khi motor dung)
 *    48..2047 : ga (2000 buoc), khong can calib dai ga nhu PWM
 */

#ifndef SDK_SERVICES_ESC_DSHOT_ESC_DSHOT_H_
#define SDK_SERVICES_ESC_DSHOT_ESC_DSHOT_H_
#include "sm_types.h"
#include "sm_hal_dshot.h"

#define ESC_DSHOT_NUM			4
#define ESC_DSHOT_THR_MIN		48U
#define ESC_DSHOT_THR_MAX		2047U

typedef enum {
	ESC_DSHOT_CMD_MOTOR_STOP = 0,
	ESC_DSHOT_CMD_BEEP1 = 1,
	ESC_DSHOT_CMD_BEEP2 = 2,
	ESC_DSHOT_CMD_BEEP3 = 3,
	ESC_DSHOT_CMD_BEEP4 = 4,
	ESC_DSHOT_CMD_BEEP5 = 5,
	ESC_DSHOT_CMD_ESC_INFO = 6,
	ESC_DSHOT_CMD_SPIN_DIRECTION_1 = 7,
	ESC_DSHOT_CMD_SPIN_DIRECTION_2 = 8,
	ESC_DSHOT_CMD_3D_MODE_OFF = 9,
	ESC_DSHOT_CMD_3D_MODE_ON = 10,
	ESC_DSHOT_CMD_SAVE_SETTINGS = 12,
	ESC_DSHOT_CMD_SPIN_DIRECTION_NORMAL = 20,
	ESC_DSHOT_CMD_SPIN_DIRECTION_REVERSED = 21,
} ESC_DSHOT_CMD;

typedef struct {
	sm_hal_dshot_t *dshot;
	PWM_CHANNEL channel[ESC_DSHOT_NUM];		/* motor[i] -> kenh TIM */
} sm_esc_dshot_cfg_t;

typedef void sm_esc_dshot_t;

sm_esc_dshot_t* sm_esc_dshot_init(const sm_esc_dshot_cfg_t *cfg);

/* m[i] = 0..1 (cung quy uoc motor_output).
 * m <= 0 hoac NaN -> 0 (dung motor). m > 0 -> 48..2047, m >= 1 -> 2047.
 * Tra -2 neu khung truoc chua phat xong (bo qua chu ky nay). */
int32_t sm_esc_dshot_write(sm_esc_dshot_t *_this, const float m[ESC_DSHOT_NUM]);

/* Gui 0 cho ca 4 ESC. Goi lien tuc khi disarm de ESC arm va giu motor dung. */
int32_t sm_esc_dshot_stop(sm_esc_dshot_t *_this);

/* Gia tri tho 0..2047 cho tung motor (de test), > 2047 bi clamp */
int32_t sm_esc_dshot_write_raw(sm_esc_dshot_t *_this, const uint16_t value[ESC_DSHOT_NUM]);

/* Gui 1 khung lenh (bit telemetry = 1) cho motor co bit trong motor_mask
 * (bit i = motor i), motor con lai nhan 0. CHI goi khi da disarm.
 * Lenh 7..21 phai gui lien tiep >= 6 lan (vd 10 chu ky flight task) moi co tac dung,
 * sau doi chieu quay can gui them SAVE_SETTINGS (cung >= 6 lan). */
int32_t sm_esc_dshot_command(sm_esc_dshot_t *_this, uint8_t motor_mask, ESC_DSHOT_CMD cmd);

#endif /* SDK_SERVICES_ESC_DSHOT_ESC_DSHOT_H_ */
