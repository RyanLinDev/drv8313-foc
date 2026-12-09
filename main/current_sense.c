#include "current_sense.h"
#include "board_pins.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "cur";

/*
 * 采样链假设（画板时按这个来，或者改下面的宏）：
 *   - 下桥臂 10 mOhm 采样电阻，差分运放 20 倍，1.65 V 偏置
 *   - 母线分压 1/11（例如 100 k / 10 k）
 *   - ADC 12 bit，3.3 V 参考
 */
#define ADC_FULL_SCALE   4095.0f
#define ADC_VREF_V       3.3f
#define SHUNT_OHM        0.010f
#define AMP_GAIN         20.0f
#define VBUS_DIVIDER     11.0f

#define CUR_A_PER_COUNT  (ADC_VREF_V / ADC_FULL_SCALE / (SHUNT_OHM * AMP_GAIN))
#define VBUS_V_PER_COUNT (ADC_VREF_V / ADC_FULL_SCALE * VBUS_DIVIDER)

#define CAL_SAMPLES      512

static adc_oneshot_unit_handle_t s_adc;
static float s_offset_a;
static float s_offset_b;

static void config_channel(adc_channel_t ch)
{
    adc_oneshot_chan_cfg_t cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ch, &cfg));
}

void current_sense_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc));

    config_channel(ADC_CH_CUR_A);
    config_channel(ADC_CH_CUR_B);
    config_channel(ADC_CH_VBUS);

    s_offset_a = 0.0f;
    s_offset_b = 0.0f;
}

void current_sense_calibrate(void)
{
    int32_t sum_a = 0;
    int32_t sum_b = 0;
    int raw = 0;

    for (int i = 0; i < CAL_SAMPLES; i++) {
        ESP_ERROR_CHECK(adc_oneshot_read(s_adc, ADC_CH_CUR_A, &raw));
        sum_a += raw;
        ESP_ERROR_CHECK(adc_oneshot_read(s_adc, ADC_CH_CUR_B, &raw));
        sum_b += raw;
    }

    const float avg_a = (float)sum_a / (float)CAL_SAMPLES;
    const float avg_b = (float)sum_b / (float)CAL_SAMPLES;

    s_offset_a = avg_a * CUR_A_PER_COUNT;
    s_offset_b = avg_b * CUR_A_PER_COUNT;

    ESP_LOGI(TAG, "zero offset: A=%.0f cnt (%.3f A), B=%.0f cnt (%.3f A)",
             avg_a, s_offset_a, avg_b, s_offset_b);

    /* 偏置应接近 VCC/2（约 2048 cnt）；明显跑偏说明运放/分压没接好 */
    if (avg_a < 1500.0f || avg_a > 2600.0f ||
        avg_b < 1500.0f || avg_b > 2600.0f) {
        ESP_LOGW(TAG, "offset out of range, check op-amp bias (expect ~2048)");
    }
}

void current_sense_read(float *ia, float *ib, float *vbus)
{
    int raw_a = 0;
    int raw_b = 0;
    int raw_v = 0;

    ESP_ERROR_CHECK(adc_oneshot_read(s_adc, ADC_CH_CUR_A, &raw_a));
    ESP_ERROR_CHECK(adc_oneshot_read(s_adc, ADC_CH_CUR_B, &raw_b));
    ESP_ERROR_CHECK(adc_oneshot_read(s_adc, ADC_CH_VBUS, &raw_v));

    if (ia) {
        *ia = (float)raw_a * CUR_A_PER_COUNT - s_offset_a;
    }
    if (ib) {
        *ib = (float)raw_b * CUR_A_PER_COUNT - s_offset_b;
    }
    if (vbus) {
        *vbus = (float)raw_v * VBUS_V_PER_COUNT;
    }
}
