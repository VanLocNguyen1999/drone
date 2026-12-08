/*
 * motor_mix.h
 *
 *  Created on: Nov 18, 2026
 *      Author: vanlo
 */

#ifndef SDK_SERVICES_MOTOR_MIX_MOTOR_MIX_H_
#define SDK_SERVICES_MOTOR_MIX_MOTOR_MIX_H_
#include "sm_types.h"

#define MOTOR_COUNT 4

typedef struct {
    float throttle;  // 0.0 -> 1.0
    float roll;      // -1.0 -> 1.0
    float pitch;     // -1.0 -> 1.0
    float yaw;       // -1.0 -> 1.0
} sm_mixer_input_t;

typedef struct {
    float motor[MOTOR_COUNT];
} sm_mixer_output_t;

/* Mixer co ban: clamp tung motor ve 0..1 */
void sm_motor_mixer_update(const sm_mixer_input_t *input,sm_mixer_output_t *output);

/* Mixer co gioi han [out_min, out_max], giu nguyen do chenh lech giua cac motor:
 * - Neu tong do chenh vuot dai cho phep: thu nho roll/pitch/yaw theo ti le.
 * - Neu motor thap nhat < out_min: nang ca 4 len (khong motor nao duoi out_min).
 * - Neu motor cao nhat > out_max: ha ca 4 xuong.
 * out_min = muc ESC chac chan con quay (idle). */
void sm_motor_mixer_update_limited(const sm_mixer_input_t *input, float out_min,
		float out_max, sm_mixer_output_t *output);
#endif /* SDK_SERVICES_MOTOR_MIX_MOTOR_MIX_H_ */
