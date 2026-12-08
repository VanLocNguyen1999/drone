/*
 * stm_hal_dshot.c
 *
 *  DShot output cho STM32F401: timer PWM + DMA burst tren update event.
 *
 *  Moi bit DShot = 1 chu ky timer (ARR + 1 = tim_clock / bitrate):
 *    bit 1 -> CCR = 75 % chu ky, bit 0 -> CCR = 37.5 % chu ky.
 *  Buffer: 16 slot bit + 2 slot CCR = 0 (keo line ve thap sau khung),
 *  moi slot 4 word cho CCR1..CCR4. DMA (normal mode) ghi vao TIMx_DMAR,
 *  timer tu phan phoi sang CCR1..4 (DBA = CCR1, DBL = 4 transfer).
 *  CCR co preload: gia tri ghi o update event n co hieu luc tu update n+1.
 *
 *  Khong dung ngat DMA: write() kiem tra stream da tu tat (het NDTR) chua.
 *  DShot600 1 khung ~30 us, flight task 500 Hz (2 ms) -> luon ranh.
 */

#include "sm_hal_dshot.h"
#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_tim.h"
#include "stm32f4xx_ll_dma.h"

#define DSHOT_FRAME_BITS		16U
#define DSHOT_TAIL_SLOTS		2U
#define DSHOT_SLOTS				(DSHOT_FRAME_BITS + DSHOT_TAIL_SLOTS)
#define DSHOT_BURST_LEN			4U			/* CCR1..CCR4 */
#define DSHOT_BUF_LEN			(DSHOT_SLOTS * DSHOT_BURST_LEN)
#define DSHOT_MIN_PERIOD_TICK	20U			/* duoi muc nay sai so duty qua lon */

#define _impl(x)				((stm_dshot_t*)(x))

/* Timer -> DMA stream/channel cua request TIMx_UP (RM0368, bang DMA1/DMA2 request).
 * Them timer khac thi them dong, vi du:
 *   TIM3_UP: DMA1 Stream2 Ch5 | TIM4_UP: DMA1 Stream6 Ch2 | TIM5_UP: DMA1 Stream0 Ch6
 * Kiem tra trung stream voi ngoai vi khac truoc khi them. */
typedef struct {
	TIM_TypeDef* m_tim;
	DMA_TypeDef* m_dma;
	uint32_t m_stream;
	uint32_t m_channel;
	uint32_t m_dma_clock;
} stm_dshot_dma_map_t;

static const stm_dshot_dma_map_t g_dshot_dma_map[] = {
	{ TIM2, DMA1, LL_DMA_STREAM_7, LL_DMA_CHANNEL_3, LL_AHB1_GRP1_PERIPH_DMA1 },
};

typedef struct stm_dshot {

	const stm_dshot_dma_map_t* m_map;
	uint32_t m_bit0;
	uint32_t m_bit1;
	uint8_t m_ch_mask;					/* bit i = kenh TIM (i + 1) da add */
	uint8_t m_init;
	uint8_t m_started;
	uint32_t m_buf[DSHOT_BUF_LEN];		/* word: TIM2 CCR 32 bit, DMAR truy cap 32 bit */
} stm_dshot_t;

/* 1 instance: hien chi co TIM2 trong bang map */
static stm_dshot_t g_dshot;

static const uint32_t g_ll_channel[SM_HAL_DSHOT_CHANNEL_MAX] = {
	LL_TIM_CHANNEL_CH1, LL_TIM_CHANNEL_CH2, LL_TIM_CHANNEL_CH3, LL_TIM_CHANNEL_CH4,
};

static const stm_dshot_dma_map_t* dshot_find_map(TIM_TypeDef* tim) {

	for (uint32_t i = 0; i < ARRAY_SIZE(g_dshot_dma_map); i++) {
		if (g_dshot_dma_map[i].m_tim == tim)
			return &g_dshot_dma_map[i];
	}
	return NULL;
}

/* Xoa FEIF, DMEIF, TEIF, HTIF, TCIF cua 1 stream (bat buoc truoc khi enable lai) */
static void dshot_dma_clear_flags(DMA_TypeDef* dma, uint32_t stream) {

	static const uint8_t shift[4] = { 0U, 6U, 16U, 22U };
	uint32_t mask = 0x3DUL << shift[stream & 3U];
	if (stream < 4U)
		dma->LIFCR = mask;
	else
		dma->HIFCR = mask;
}

static void dshot_dma_disable(const stm_dshot_dma_map_t* map) {

	LL_DMA_DisableStream(map->m_dma, map->m_stream);
	while (LL_DMA_IsEnabledStream(map->m_dma, map->m_stream)) {
	}
	dshot_dma_clear_flags(map->m_dma, map->m_stream);
}

sm_hal_dshot_t* sm_hal_dshot_init(void* tim_handle, uint32_t tim_clock_hz, SM_HAL_DSHOT_RATE rate) {

	if (!tim_handle || tim_clock_hz == 0U || (uint32_t) rate == 0U)
		return NULL;

	TIM_TypeDef* tim = (TIM_TypeDef*) tim_handle;
	const stm_dshot_dma_map_t* map = dshot_find_map(tim);
	if (!map)
		return NULL;

	uint32_t period = tim_clock_hz / (uint32_t) rate;		/* tick / bit */
	if (period < DSHOT_MIN_PERIOD_TICK)
		return NULL;

	stm_dshot_t* this = &g_dshot;
	memset(this, 0, sizeof(*this));
	this->m_map = map;
	this->m_bit0 = (period * 3U + 4U) / 8U;		/* 37.5 % */
	this->m_bit1 = (period * 3U + 2U) / 4U;		/* 75 % */

	/* Timer: tick = tim_clock, 1 chu ky = 1 bit */
	LL_TIM_DisableCounter(tim);
	LL_TIM_DisableDMAReq_UPDATE(tim);
	LL_TIM_SetPrescaler(tim, 0U);
	LL_TIM_SetCounterMode(tim, LL_TIM_COUNTERMODE_UP);
	LL_TIM_SetAutoReload(tim, period - 1U);
	LL_TIM_EnableARRPreload(tim);
	for (uint32_t i = 0; i < SM_HAL_DSHOT_CHANNEL_MAX; i++) {
		LL_TIM_CC_DisableChannel(tim, g_ll_channel[i]);
		LL_TIM_OC_SetMode(tim, g_ll_channel[i], LL_TIM_OCMODE_PWM1);
		LL_TIM_OC_SetPolarity(tim, g_ll_channel[i], LL_TIM_OCPOLARITY_HIGH);
		LL_TIM_OC_EnablePreload(tim, g_ll_channel[i]);
	}
	LL_TIM_OC_SetCompareCH1(tim, 0U);
	LL_TIM_OC_SetCompareCH2(tim, 0U);
	LL_TIM_OC_SetCompareCH3(tim, 0U);
	LL_TIM_OC_SetCompareCH4(tim, 0U);
	LL_TIM_ConfigDMABurst(tim, LL_TIM_DMABURST_BASEADDR_CCR1, LL_TIM_DMABURST_LENGTH_4TRANSFERS);
	LL_TIM_GenerateEvent_UPDATE(tim);			/* nap ARR/CCR preload */

	/* DMA: memory -> TIMx_DMAR, word, normal mode */
	LL_AHB1_GRP1_EnableClock(map->m_dma_clock);
	dshot_dma_disable(map);
	LL_DMA_SetChannelSelection(map->m_dma, map->m_stream, map->m_channel);
	LL_DMA_SetDataTransferDirection(map->m_dma, map->m_stream, LL_DMA_DIRECTION_MEMORY_TO_PERIPH);
	LL_DMA_SetStreamPriorityLevel(map->m_dma, map->m_stream, LL_DMA_PRIORITY_VERYHIGH);
	LL_DMA_SetMode(map->m_dma, map->m_stream, LL_DMA_MODE_NORMAL);
	LL_DMA_SetPeriphIncMode(map->m_dma, map->m_stream, LL_DMA_PERIPH_NOINCREMENT);
	LL_DMA_SetMemoryIncMode(map->m_dma, map->m_stream, LL_DMA_MEMORY_INCREMENT);
	LL_DMA_SetPeriphSize(map->m_dma, map->m_stream, LL_DMA_PDATAALIGN_WORD);
	LL_DMA_SetMemorySize(map->m_dma, map->m_stream, LL_DMA_MDATAALIGN_WORD);
	LL_DMA_DisableFifoMode(map->m_dma, map->m_stream);
	LL_DMA_SetPeriphAddress(map->m_dma, map->m_stream, (uint32_t) &tim->DMAR);
	LL_DMA_SetMemoryAddress(map->m_dma, map->m_stream, (uint32_t) this->m_buf);

	this->m_init = 1;
	return this;
}

int32_t sm_hal_dshot_deinit(sm_hal_dshot_t* _this) {

	if (!_this)
		return -1;
	sm_hal_dshot_stop(_this);
	_impl(_this)->m_init = 0;
	return 0;
}

int32_t sm_hal_dshot_add_channel(sm_hal_dshot_t* _this, PWM_CHANNEL channel) {

	if (!_this || !_impl(_this)->m_init || channel < PWM_CHANNEL_1 || channel > PWM_CHANNEL_4)
		return -1;

	stm_dshot_t* this = _impl(_this);
	uint8_t bit = (uint8_t) (1U << (channel - PWM_CHANNEL_1));
	if (this->m_ch_mask & bit)
		return -1;
	this->m_ch_mask |= bit;
	if (this->m_started)
		LL_TIM_CC_EnableChannel(this->m_map->m_tim, g_ll_channel[channel - PWM_CHANNEL_1]);
	return 0;
}

int32_t sm_hal_dshot_start(sm_hal_dshot_t* _this) {

	if (!_this || !_impl(_this)->m_init)
		return -1;

	stm_dshot_t* this = _impl(_this);
	TIM_TypeDef* tim = this->m_map->m_tim;

	LL_TIM_GenerateEvent_UPDATE(tim);
	for (uint32_t i = 0; i < SM_HAL_DSHOT_CHANNEL_MAX; i++) {
		if (this->m_ch_mask & (1U << i))
			LL_TIM_CC_EnableChannel(tim, g_ll_channel[i]);
	}
	if (IS_TIM_BREAK_INSTANCE(tim))
		LL_TIM_EnableAllOutputs(tim);
	LL_TIM_EnableCounter(tim);
	this->m_started = 1;
	return 0;
}

int32_t sm_hal_dshot_stop(sm_hal_dshot_t* _this) {

	if (!_this || !_impl(_this)->m_init)
		return -1;

	stm_dshot_t* this = _impl(_this);
	TIM_TypeDef* tim = this->m_map->m_tim;

	LL_TIM_DisableDMAReq_UPDATE(tim);
	dshot_dma_disable(this->m_map);
	LL_TIM_DisableCounter(tim);
	LL_TIM_OC_SetCompareCH1(tim, 0U);
	LL_TIM_OC_SetCompareCH2(tim, 0U);
	LL_TIM_OC_SetCompareCH3(tim, 0U);
	LL_TIM_OC_SetCompareCH4(tim, 0U);
	LL_TIM_GenerateEvent_UPDATE(tim);
	for (uint32_t i = 0; i < SM_HAL_DSHOT_CHANNEL_MAX; i++)
		LL_TIM_CC_DisableChannel(tim, g_ll_channel[i]);
	if (IS_TIM_BREAK_INSTANCE(tim))
		LL_TIM_DisableAllOutputs(tim);
	this->m_started = 0;
	return 0;
}

int32_t sm_hal_dshot_write(sm_hal_dshot_t* _this, const uint16_t frame[SM_HAL_DSHOT_CHANNEL_MAX]) {

	if (!_this || !frame || !_impl(_this)->m_init || !_impl(_this)->m_started)
		return -1;

	stm_dshot_t* this = _impl(_this);
	const stm_dshot_dma_map_t* map = this->m_map;

	if (LL_DMA_IsEnabledStream(map->m_dma, map->m_stream))
		return -2;

	/* Bo request cu truoc khi doi buffer, tranh burst lech kenh */
	LL_TIM_DisableDMAReq_UPDATE(map->m_tim);

	uint32_t* p = this->m_buf;
	for (uint32_t b = 0; b < DSHOT_FRAME_BITS; b++) {
		uint32_t shift = (DSHOT_FRAME_BITS - 1U) - b;		/* MSB truoc */
		for (uint32_t c = 0; c < SM_HAL_DSHOT_CHANNEL_MAX; c++) {
			if (this->m_ch_mask & (1U << c))
				*p++ = ((frame[c] >> shift) & 1U) ? this->m_bit1 : this->m_bit0;
			else
				*p++ = 0U;
		}
	}
	for (uint32_t i = 0; i < DSHOT_TAIL_SLOTS * DSHOT_BURST_LEN; i++)
		*p++ = 0U;

	__DMB();		/* buffer phai nam het trong RAM truoc khi DMA doc */

	dshot_dma_clear_flags(map->m_dma, map->m_stream);
	LL_DMA_SetDataLength(map->m_dma, map->m_stream, DSHOT_BUF_LEN);
	LL_DMA_EnableStream(map->m_dma, map->m_stream);
	LL_TIM_EnableDMAReq_UPDATE(map->m_tim);
	return 0;
}

bool sm_hal_dshot_is_busy(sm_hal_dshot_t* _this) {

	if (!_this || !_impl(_this)->m_init)
		return false;
	const stm_dshot_dma_map_t* map = _impl(_this)->m_map;
	return LL_DMA_IsEnabledStream(map->m_dma, map->m_stream) ? true : false;
}
