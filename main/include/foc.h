#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    FOC_IDLE = 0,
    FOC_RUN,
    FOC_OPEN_LOOP,
    FOC_FAULT,
} foc_state_t;

void foc_init(void);
void foc_step(void);

void foc_start(float iq_a);
void foc_stop(void);
void foc_clear_fault(void);

void foc_set_iq(float iq_a);
void foc_set_dir(int dir);
void foc_set_open_loop(bool on);
void foc_set_ol_hz(float hz);
void foc_set_hall_offset(float deg);

foc_state_t foc_state(void);
const char *foc_state_name(void);

float foc_iq_ref(void);
float foc_id(void);
float foc_iq(void);
float foc_vbus(void);
float foc_speed_rpm(void);
float foc_angle_deg(void);
float foc_hall_offset_deg(void);
uint8_t foc_hall_raw(void);

/* 最近一次故障码，0 表示无故障 */
uint32_t foc_fault_code(void);
