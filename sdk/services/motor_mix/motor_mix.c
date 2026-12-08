/*
 * motor_mix.c
 *
 *  Created on: Nov 18, 2026
 *      Author: vanlo
 */

#include "motor_mix.h"

void sm_motor_mixer_update(const sm_mixer_input_t *input,
		sm_mixer_output_t *output) {
	if (!input || !output)
		return;

	float t = clampf(input->throttle, 0.0f, 1.0f);

	float r = input->roll;
	float p = input->pitch;
	float y = input->yaw;

	// X configuration (props-in, nhin tu tren xuong):
	// M1: Front Left  - CW
	// M2: Front Right - CCW
	// M3: Rear Right  - CW
	// M4: Rear Left   - CCW
	// roll+ = nghieng phai, pitch+ = cui dau, yaw+ = quay trai (CCW, gz+ khi Z huong len)
	// yaw+: tang motor CW -> phan luc lam than quay CCW
	float m1 = t + r - p + y;
	float m2 = t - r - p - y;
	float m3 = t - r + p + y;
	float m4 = t + r + p - y;

	output->motor[0] = clampf(m1, 0.0f, 1.0f);
	output->motor[1] = clampf(m2, 0.0f, 1.0f);
	output->motor[2] = clampf(m3, 0.0f, 1.0f);
	output->motor[3] = clampf(m4, 0.0f, 1.0f);
}

void sm_motor_mixer_update_limited(const sm_mixer_input_t *input, float out_min,
		float out_max, sm_mixer_output_t *output) {
	if (!input || !output)
		return;
	if (!(out_min >= 0.0f) || !(out_max <= 1.0f) || !(out_min < out_max))
		return;

	float t = clampf(input->throttle, out_min, out_max);
	float r = input->roll;
	float p = input->pitch;
	float y = input->yaw;

	/* Phan chenh lech cua tung motor (cung dau voi sm_motor_mixer_update) */
	float d[MOTOR_COUNT];
	d[0] =  r - p + y;	// M1 FL CW
	d[1] = -r - p - y;	// M2 FR CCW
	d[2] = -r + p + y;	// M3 RR CW
	d[3] =  r + p - y;	// M4 RL CCW

	float d_max = d[0], d_min = d[0];
	for (uint32_t i = 1; i < MOTOR_COUNT; i++) {
		if (d[i] > d_max) d_max = d[i];
		if (d[i] < d_min) d_min = d[i];
	}

	/* 1. Do chenh qua lon so voi dai cho phep -> thu nho theo ti le */
	float span = d_max - d_min;
	float range = out_max - out_min;
	if (span > range && span > 0.0f) {
		float k = range / span;
		for (uint32_t i = 0; i < MOTOR_COUNT; i++) d[i] *= k;
		d_max *= k;
		d_min *= k;
	}

	/* 2. Dich throttle de motor thap nhat >= out_min, cao nhat <= out_max */
	if (t + d_min < out_min)
		t = out_min - d_min;
	if (t + d_max > out_max)
		t = out_max - d_max;

	for (uint32_t i = 0; i < MOTOR_COUNT; i++)
		output->motor[i] = clampf(t + d[i], out_min, out_max);
}
