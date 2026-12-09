#pragma once

#include "driver/gpio.h"
#include "driver/ledc.h"

/*
 * 接线（ESP32-WROOM / DevKit，按自己的板子改）：
 *
 *   ESP32            DRV8313
 *   GPIO25  -------> IN1       三相 PWM，20 kHz
 *   GPIO26  -------> IN2
 *   GPIO27  -------> IN3
 *   GPIO32  -------> EN1       运行时常高；拉低即高阻
 *   GPIO33  -------> EN2
 *   GPIO14  -------> EN3
 *   GPIO23  -------> nSLEEP
 *   GPIO22  <------- nFAULT    开漏低有效，内部上拉
 *
 *   HALL_U/V/W -> GPIO18/19/21，霍尔 3.3 V 供电，开漏输出需上拉
 *   相电流 A/B -> GPIO34/35（ADC1_CH6/CH7，输入专用脚）
 *   母线电压   -> GPIO36（ADC1_CH0，外部分压）
 *
 * 注意：
 *   - DRV8313 每个半桥只有一个 IN 输入，上下管互补由芯片内部完成；
 *     本项目不配置外部死区，上电前务必用示波器确认上下管无直通。
 *   - VM 8~60 V，ESP32 与功率地必须共地；首次上电用 12 V 限流电源。
 */

#define PIN_IN1        GPIO_NUM_25
#define PIN_IN2        GPIO_NUM_26
#define PIN_IN3        GPIO_NUM_27

#define PIN_EN1        GPIO_NUM_32
#define PIN_EN2        GPIO_NUM_33
#define PIN_EN3        GPIO_NUM_14

#define PIN_NSLEEP     GPIO_NUM_23
#define PIN_NFAULT     GPIO_NUM_22

#define PIN_HALL_U     GPIO_NUM_18
#define PIN_HALL_V     GPIO_NUM_19
#define PIN_HALL_W     GPIO_NUM_21

/* ADC1 通道（ESP32：CH6=GPIO34，CH7=GPIO35，CH0=GPIO36） */
#define ADC_CH_CUR_A   6
#define ADC_CH_CUR_B   7
#define ADC_CH_VBUS    0

/* PWM：20 kHz，10 位分辨率 */
#define PWM_FREQ_HZ    20000
#define PWM_RES_BITS   LEDC_TIMER_10_BIT
#define PWM_MAX_DUTY   ((1u << 10) - 1)

/* 电流环节拍：10 kHz（100 us） */
#define FOC_LOOP_HZ    10000
#define FOC_LOOP_US    (1000000 / FOC_LOOP_HZ)
#define FOC_DT         (1.0f / (float)FOC_LOOP_HZ)

/* 极对数，按实际电机改 */
#define MOTOR_POLE_PAIRS   7
