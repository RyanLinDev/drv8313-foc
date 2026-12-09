#include "drv8313.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "drv8313";

static const gpio_num_t s_in_pin[3] = {PIN_IN1, PIN_IN2, PIN_IN3};
static const gpio_num_t s_en_pin[3] = {PIN_EN1, PIN_EN2, PIN_EN3};
static const ledc_channel_t s_ch[3] = {
    LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2,
};

static bool s_enabled;

static void write_duty(int ph, float duty)
{
    if (duty < 0.0f) {
        duty = 0.0f;
    } else if (duty > 1.0f) {
        duty = 1.0f;
    }
    const uint32_t raw = (uint32_t)(duty * (float)PWM_MAX_DUTY);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, s_ch[ph], raw);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, s_ch[ph]);
}

void drv8313_init(void)
{
    const uint64_t out_mask = (1ULL << PIN_EN1) | (1ULL << PIN_EN2) |
                              (1ULL << PIN_EN3) | (1ULL << PIN_NSLEEP);

    gpio_config_t out_cfg = {
        .pin_bit_mask = out_mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&out_cfg));

    /* 上电先保证驱动休眠、三相高阻 */
    gpio_set_level(PIN_NSLEEP, 0);
    for (int i = 0; i < 3; i++) {
        gpio_set_level(s_en_pin[i], 0);
    }

    gpio_config_t fault_cfg = {
        .pin_bit_mask = (1ULL << PIN_NFAULT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&fault_cfg));

    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RES_BITS,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    for (int i = 0; i < 3; i++) {
        ledc_channel_config_t ch = {
            .gpio_num = s_in_pin[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = s_ch[i],
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
        write_duty(i, 0.0f);
    }

    s_enabled = false;
    ESP_LOGI(TAG, "init ok, pwm %d Hz", PWM_FREQ_HZ);
}

void drv8313_enable(bool on)
{
    if (on == s_enabled) {
        return;
    }

    if (on) {
        /* 先给 50% 零矢量，再开 EN，避免一上电就是某个方向的最大电压 */
        for (int i = 0; i < 3; i++) {
            write_duty(i, 0.5f);
        }
        gpio_set_level(PIN_NSLEEP, 1);
        vTaskDelay(pdMS_TO_TICKS(2));   /* tWAKE 约 1 ms */
        for (int i = 0; i < 3; i++) {
            gpio_set_level(s_en_pin[i], 1);
        }
    } else {
        for (int i = 0; i < 3; i++) {
            gpio_set_level(s_en_pin[i], 0);
        }
        for (int i = 0; i < 3; i++) {
            write_duty(i, 0.5f);
        }
        gpio_set_level(PIN_NSLEEP, 0);
    }

    s_enabled = on;
}

void drv8313_set_pwm3(float da, float db, float dc)
{
    write_duty(0, da);
    write_duty(1, db);
    write_duty(2, dc);
}

void drv8313_coast(void)
{
    for (int i = 0; i < 3; i++) {
        gpio_set_level(s_en_pin[i], 0);
        write_duty(i, 0.5f);
    }
    gpio_set_level(PIN_NSLEEP, 0);
    s_enabled = false;
}

bool drv8313_faulted(void)
{
    /* nFAULT 开漏低有效 */
    return gpio_get_level(PIN_NFAULT) == 0;
}
