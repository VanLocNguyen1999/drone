/*
 * esc_dshot.c
 */

#include "esc_dshot.h"

#define _impl(x) ((sm_esc_dshot_impl_t*)(x))

typedef struct {
	sm_esc_dshot_cfg_t m_cfg;
	uint8_t m_init;
} sm_esc_dshot_impl_t;

static sm_esc_dshot_impl_t g_esc_dshot;

/* Khung 16 bit: [11 bit gia tri][1 bit telemetry][4 bit CRC] */
static uint16_t esc_dshot_pack(uint16_t value, uint8_t telemetry) {

	uint16_t packet = (uint16_t) ((value << 1) | (telemetry ? 1U : 0U));
	uint16_t crc = (uint16_t) ((packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0FU);
	return (uint16_t) ((packet << 4) | crc);
}

static uint16_t esc_dshot_from_float(float m) {

	if (!isfinite(m) || m <= 0.0f)
		return 0U;
	if (m >= 1.0f)
		return ESC_DSHOT_THR_MAX;
	uint32_t v = ESC_DSHOT_THR_MIN
			+ (uint32_t) (m * (float) (ESC_DSHOT_THR_MAX - ESC_DSHOT_THR_MIN) + 0.5f);
	return (uint16_t) ((v > ESC_DSHOT_THR_MAX) ? ESC_DSHOT_THR_MAX : v);
}

/* value[i] theo thu tu motor -> frame theo kenh TIM */
static int32_t esc_dshot_send(sm_esc_dshot_impl_t *this, const uint16_t value[ESC_DSHOT_NUM],
		uint8_t telemetry) {

	uint16_t frame[SM_HAL_DSHOT_CHANNEL_MAX] = { 0 };
	for (uint32_t i = 0; i < ESC_DSHOT_NUM; i++) {
		uint16_t v = (value[i] > ESC_DSHOT_THR_MAX) ? ESC_DSHOT_THR_MAX : value[i];
		frame[this->m_cfg.channel[i] - PWM_CHANNEL_1] = esc_dshot_pack(v, telemetry);
	}
	return sm_hal_dshot_write(this->m_cfg.dshot, frame);
}

sm_esc_dshot_t* sm_esc_dshot_init(const sm_esc_dshot_cfg_t *cfg) {

	if (!cfg || !cfg->dshot)
		return NULL;

	/* Kenh hop le va khong trung */
	uint8_t used = 0;
	for (uint32_t i = 0; i < ESC_DSHOT_NUM; i++) {
		PWM_CHANNEL ch = cfg->channel[i];
		if (ch < PWM_CHANNEL_1 || ch > PWM_CHANNEL_4)
			return NULL;
		uint8_t bit = (uint8_t) (1U << (ch - PWM_CHANNEL_1));
		if (used & bit)
			return NULL;
		used |= bit;
	}

	sm_esc_dshot_impl_t *this = &g_esc_dshot;
	this->m_cfg = *cfg;
	this->m_init = 1;
	sm_esc_dshot_stop(this);
	return this;
}

int32_t sm_esc_dshot_write(sm_esc_dshot_t *_this, const float m[ESC_DSHOT_NUM]) {

	if (!_this || !m || !_impl(_this)->m_init)
		return -1;

	uint16_t value[ESC_DSHOT_NUM];
	for (uint32_t i = 0; i < ESC_DSHOT_NUM; i++)
		value[i] = esc_dshot_from_float(m[i]);
	return esc_dshot_send(_impl(_this), value, 0);
}

int32_t sm_esc_dshot_stop(sm_esc_dshot_t *_this) {

	if (!_this || !_impl(_this)->m_init)
		return -1;

	const uint16_t zero[ESC_DSHOT_NUM] = { 0 };
	return esc_dshot_send(_impl(_this), zero, 0);
}

int32_t sm_esc_dshot_write_raw(sm_esc_dshot_t *_this, const uint16_t value[ESC_DSHOT_NUM]) {

	if (!_this || !value || !_impl(_this)->m_init)
		return -1;
	return esc_dshot_send(_impl(_this), value, 0);
}

int32_t sm_esc_dshot_command(sm_esc_dshot_t *_this, uint8_t motor_mask, ESC_DSHOT_CMD cmd) {

	if (!_this || !_impl(_this)->m_init || (uint32_t) cmd >= ESC_DSHOT_THR_MIN)
		return -1;

	uint16_t value[ESC_DSHOT_NUM];
	for (uint32_t i = 0; i < ESC_DSHOT_NUM; i++)
		value[i] = (motor_mask & (1U << i)) ? (uint16_t) cmd : 0U;
	return esc_dshot_send(_impl(_this), value, 1);
}
