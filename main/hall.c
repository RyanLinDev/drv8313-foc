#include "hall.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "hall";

/* 120 度霍尔原始码 -> 扇区 1..6；0/7 为非法组合 */
static const int8_t k_sector[8] = {0, 6, 4, 5, 2, 1, 3, 0};

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t s_edges;
static volatile int64_t s_edge_us;
static volatile int64_t s_last_isr_us;
static volatile uint8_t s_state;
static uint32_t s_seen_edges;

static void IRAM_ATTR hall_isr(void *arg)
{
    (void)arg;
    const int64_t now = esp_timer_get_time();
    const uint8_t st = (uint8_t)((gpio_get_level(PIN_HALL_U) << 2) |
                                 (gpio_get_level(PIN_HALL_V) << 1) |
                                 gpio_get_level(PIN_HALL_W));

    portENTER_CRITICAL_ISR(&s_mux);
    /* 20 us 软件去抖，覆盖霍尔 RC 滤波后的毛刺 */
    if ((now - s_last_isr_us) >= 20) {
        s_last_isr_us = now;
        s_state = st;
        s_edge_us = now;
        s_edges++;
    }
    portEXIT_CRITICAL_ISR(&s_mux);
}

void hall_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << PIN_HALL_U) | (1ULL << PIN_HALL_V) |
                        (1ULL << PIN_HALL_W),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_HALL_U, hall_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_HALL_V, hall_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_HALL_W, hall_isr, NULL));

    s_state = hall_read_raw();
    s_edge_us = esp_timer_get_time();
    ESP_LOGI(TAG, "hall init, raw=%d sector=%d", s_state, hall_sector(s_state));
}

uint8_t hall_read_raw(void)
{
    const uint8_t u = (uint8_t)gpio_get_level(PIN_HALL_U);
    const uint8_t v = (uint8_t)gpio_get_level(PIN_HALL_V);
    const uint8_t w = (uint8_t)gpio_get_level(PIN_HALL_W);
    return (uint8_t)((u << 2) | (v << 1) | w);
}

int8_t hall_sector(uint8_t raw)
{
    return k_sector[raw & 0x07];
}

bool hall_take_event(hall_event_t *ev)
{
    bool got = false;

    taskENTER_CRITICAL(&s_mux);
    if (s_edges != s_seen_edges) {
        s_seen_edges = s_edges;
        ev->raw = s_state;
        ev->sector = hall_sector(s_state);
        ev->us = s_edge_us;
        got = true;
    }
    taskEXIT_CRITICAL(&s_mux);

    return got;
}
