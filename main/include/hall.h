#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t raw;      /* U<<2 | V<<1 | W */
    int8_t sector;    /* 1..6，0 表示非法组合 */
    int64_t us;       /* 跳变时间戳 */
} hall_event_t;

void hall_init(void);
uint8_t hall_read_raw(void);
int8_t hall_sector(uint8_t raw);

/* 取一次新跳变事件，无新事件返回 false */
bool hall_take_event(hall_event_t *ev);
