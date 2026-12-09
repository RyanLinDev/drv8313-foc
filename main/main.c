#include <stdio.h>

#include "board_pins.h"
#include "current_sense.h"
#include "drv8313.h"
#include "foc.h"
#include "hall.h"

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "app";

static float s_iq_cmd = 0.5f;
static int s_dir = 1;
static float s_ol_hz = 2.0f;

static void print_status(void)
{
    printf("[%s] iq*=%+.2fA id=%+.2fA iq=%+.2fA vbus=%.1fV "
           "speed=%+.0frpm angle=%.0fdeg hall=%d offset=%.0fdeg\n",
           foc_state_name(), foc_iq_ref(), foc_id(), foc_iq(), foc_vbus(),
           foc_speed_rpm(), foc_angle_deg(), foc_hall_raw(),
           foc_hall_offset_deg());
    if (foc_state() == FOC_FAULT) {
        printf("fault code=%u (1=DRV 2=OC 3=UV 4=HALL 5=STALL)\n",
               (unsigned)foc_fault_code());
    }
}

static void print_help(void)
{
    printf("\n"
           "  g      start / 启动（按当前模式）\n"
           "  s      stop  / 停止\n"
           "  + -    Iq 目标 +-0.1 A\n"
           "  d      reverse / 换向\n"
           "  o      toggle open-loop V/f / 开环试转\n"
           "  [ ]    开环电频率 -+1 Hz\n"
           "  k K    霍尔角度偏置 +-5 度（对电流最小/力矩最大）\n"
           "  0      偏置清零\n"
           "  i      status / 状态\n"
           "  c      clear fault / 清故障\n"
           "  h      help\n\n");
}

static void handle_cmd(char c)
{
    switch (c) {
    case 'g':
    case 'G':
        foc_start(s_iq_cmd);
        break;

    case 's':
    case 'S':
        foc_stop();
        break;

    case '+':
    case '=':
        s_iq_cmd += 0.1f;
        if (s_iq_cmd > 3.0f) {
            s_iq_cmd = 3.0f;
        }
        foc_set_iq(s_iq_cmd * (float)s_dir);
        printf("iq target %.2f A\n", s_iq_cmd);
        break;

    case '-':
        s_iq_cmd -= 0.1f;
        if (s_iq_cmd < 0.0f) {
            s_iq_cmd = 0.0f;
        }
        foc_set_iq(s_iq_cmd * (float)s_dir);
        printf("iq target %.2f A\n", s_iq_cmd);
        break;

    case 'd':
    case 'D':
        s_dir = -s_dir;
        foc_set_dir(s_dir);
        printf("dir %s\n", s_dir < 0 ? "REV" : "FWD");
        break;

    case 'o':
    case 'O':
        foc_set_open_loop(foc_state() != FOC_OPEN_LOOP);
        printf("open-loop %s (restart with s then g)\n",
               (foc_state() != FOC_OPEN_LOOP) ? "on" : "off");
        break;

    case '[':
        s_ol_hz -= 1.0f;
        if (s_ol_hz < 0.5f) {
            s_ol_hz = 0.5f;
        }
        foc_set_ol_hz(s_ol_hz);
        printf("open-loop %.0f Hz elec\n", s_ol_hz);
        break;

    case ']':
        s_ol_hz += 1.0f;
        if (s_ol_hz > 30.0f) {
            s_ol_hz = 30.0f;
        }
        foc_set_ol_hz(s_ol_hz);
        printf("open-loop %.0f Hz elec\n", s_ol_hz);
        break;

    case 'k':
        foc_set_hall_offset(foc_hall_offset_deg() + 5.0f);
        printf("hall offset %.0f deg\n", foc_hall_offset_deg());
        break;

    case 'K':
        foc_set_hall_offset(foc_hall_offset_deg() - 5.0f);
        printf("hall offset %.0f deg\n", foc_hall_offset_deg());
        break;

    case '0':
        foc_set_hall_offset(0.0f);
        printf("hall offset 0 deg\n");
        break;

    case 'i':
    case 'I':
        print_status();
        break;

    case 'c':
    case 'C':
        foc_clear_fault();
        break;

    case 'h':
    case 'H':
    case '?':
        print_help();
        break;

    default:
        break;
    }
}

static void console_task(void *arg)
{
    (void)arg;
    uint8_t buf[32];
    int div = 0;

    print_help();
    print_status();

    for (;;) {
        const int n = uart_read_bytes(UART_NUM_0, buf, sizeof(buf),
                                      pdMS_TO_TICKS(50));
        for (int i = 0; i < n; i++) {
            handle_cmd((char)buf[i]);
        }

        if (++div >= 10) {   /* 约 500 ms */
            div = 0;
            if (foc_state() != FOC_IDLE) {
                print_status();
            }
        }
    }
}

static void control_tick(void *arg)
{
    (void)arg;
    foc_step();
}

void app_main(void)
{
    const uart_config_t uart_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &uart_cfg));

    ESP_LOGI(TAG, "DRV8313 hall FOC demo, ESP32");

    drv8313_init();
    current_sense_init();
    current_sense_calibrate();
    hall_init();
    foc_init();

    const esp_timer_create_args_t timer_args = {
        .callback = control_tick,
        .name = "foc",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, FOC_LOOP_US));

    xTaskCreate(console_task, "console", 4096, NULL, 5, NULL);
}
