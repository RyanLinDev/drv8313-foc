#include "foc.h"
#include "board_pins.h"
#include "current_sense.h"
#include "drv8313.h"
#include "hall.h"

#include <math.h>
#include <stddef.h>

#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "foc";

#define PI_F            3.14159265f
#define TWO_PI_F        6.28318531f
#define DEG2RAD         (PI_F / 180.0f)
#define RAD2DEG         (180.0f / PI_F)
#define SECTOR_RAD      (PI_F / 3.0f)

#define IQ_LIMIT_A      3.0f
#define I_FAULT_A       4.0f
#define VBUS_MIN_V      8.0f
#define VBUS_MAX_V      60.0f
#define HALL_BAD_US     20000
#define STALL_US        500000
#define VOLT_LIMIT_FRAC 0.55f
#define OL_VOLT_FRAC    0.08f

typedef struct {
    float kp;
    float ki;
    float integ;
} pi_t;

enum {
    FAULT_NONE = 0,
    FAULT_DRV,
    FAULT_OVER_CURRENT,
    FAULT_UNDER_VOLTAGE,
    FAULT_HALL,
    FAULT_STALL,
};

static volatile foc_state_t s_state = FOC_IDLE;

static float s_iq_ref;
static int s_dir_cmd = 1;
static bool s_ol;
static float s_ol_hz = 2.0f;
static float s_ol_angle;

static float s_angle;
static float s_speed;
static int8_t s_sector;
static int8_t s_hall_dir = 1;
static int64_t s_edge_us;
static int64_t s_last_edge_us;
static int64_t s_start_us;
static int8_t s_last_raw;

static float s_hall_offset_deg;

static float s_ia;
static float s_ib;
static float s_id;
static float s_iq;
static float s_vbus;

static pi_t s_pi_d;
static pi_t s_pi_q;

static uint32_t s_fault = FAULT_NONE;

static float wrap_angle(float a)
{
    a = fmodf(a, TWO_PI_F);
    if (a < 0.0f) {
        a += TWO_PI_F;
    }
    return a;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static float pi_step(pi_t *p, float err, float limit)
{
    p->integ += p->ki * err * FOC_DT;
    p->integ = clampf(p->integ, -limit, limit);

    const float out = p->kp * err + p->integ;
    return clampf(out, -limit, limit);
}

static void enter_fault(uint32_t code)
{
    if (s_state != FOC_FAULT) {
        ESP_LOGE(TAG, "FAULT code=%u", (unsigned)code);
    }
    s_state = FOC_FAULT;
    s_fault = code;
    drv8313_coast();
}

/* 返回 false 表示霍尔非法/未接 */
static bool hall_update(int64_t now, bool new_edge, const hall_event_t *ev)
{
    if (new_edge) {
        if (ev->sector == 0) {
            s_last_raw = (int8_t)ev->raw;
            return false;
        }

        const int64_t dt = ev->us - s_last_edge_us;
        if (s_last_edge_us > 0 && dt > 100 && dt < 1000000) {
            float w = SECTOR_RAD / ((float)dt * 1e-6f);
            const int delta = (ev->sector - s_sector + 6) % 6;
            if (delta == 1) {
                s_hall_dir = 1;
            } else if (delta == 5) {
                s_hall_dir = -1;
            }
            if (s_hall_dir < 0) {
                w = -w;
            }
            s_speed = (fabsf(s_speed) < 1.0f) ? w
                                              : (0.7f * s_speed + 0.3f * w);
        }

        s_sector = ev->sector;
        s_edge_us = ev->us;
        s_last_edge_us = ev->us;
        s_last_raw = (int8_t)ev->raw;
    }

    if (s_sector == 0) {
        return false;
    }

    const float base = (float)(s_sector - 1) * SECTOR_RAD;
    const float elapsed = (float)(now - s_edge_us) * 1e-6f;

    float rel;
    if (fabsf(s_speed) < 5.0f) {
        /* 低速时转速估计噪声大，直接取扇区中心 */
        rel = SECTOR_RAD * 0.5f;
    } else {
        rel = (s_hall_dir > 0) ? s_speed * elapsed
                               : SECTOR_RAD + s_speed * elapsed;
        rel = clampf(rel, 0.0f, SECTOR_RAD);
    }

    s_angle = wrap_angle(base + rel + s_hall_offset_deg * DEG2RAD);
    return true;
}

static void svpwm(float valpha, float vbeta, float vbus, float duty[3])
{
    const float vlimit = vbus * VOLT_LIMIT_FRAC;
    const float mag = sqrtf(valpha * valpha + vbeta * vbeta);
    if (mag > vlimit && mag > 0.0f) {
        const float k = vlimit / mag;
        valpha *= k;
        vbeta *= k;
    }

    const float va = valpha;
    const float vb = -0.5f * valpha + 0.5f * 1.73205081f * vbeta;
    const float vc = -0.5f * valpha - 0.5f * 1.73205081f * vbeta;

    const float vmax = fmaxf(va, fmaxf(vb, vc));
    const float vmin = fminf(va, fminf(vb, vc));
    const float voff = 0.5f * (vmax + vmin);

    const float inv_bus = (vbus > 1.0f) ? (1.0f / vbus) : 0.0f;
    duty[0] = clampf(0.5f + (va - voff) * inv_bus, 0.02f, 0.98f);
    duty[1] = clampf(0.5f + (vb - voff) * inv_bus, 0.02f, 0.98f);
    duty[2] = clampf(0.5f + (vc - voff) * inv_bus, 0.02f, 0.98f);
}

void foc_init(void)
{
    s_pi_d.kp = 1.0f;
    s_pi_d.ki = 250.0f;
    s_pi_d.integ = 0.0f;
    s_pi_q.kp = 1.0f;
    s_pi_q.ki = 250.0f;
    s_pi_q.integ = 0.0f;

    s_iq_ref = 0.0f;
    s_sector = hall_sector(hall_read_raw());
    s_last_raw = (int8_t)hall_read_raw();
    s_edge_us = esp_timer_get_time();
    s_last_edge_us = s_edge_us;
    s_state = FOC_IDLE;
}

void foc_start(float iq_a)
{
    s_iq_ref = clampf(fabsf(iq_a), 0.0f, IQ_LIMIT_A) * (float)s_dir_cmd;
    s_pi_d.integ = 0.0f;
    s_pi_q.integ = 0.0f;
    s_fault = FAULT_NONE;

    const int64_t now = esp_timer_get_time();
    s_start_us = now;
    s_edge_us = now;

    s_sector = hall_sector(hall_read_raw());
    s_last_raw = (int8_t)hall_read_raw();
    if (s_sector == 0) {
        ESP_LOGW(TAG, "hall invalid at start: raw=%d", s_last_raw);
    }

    if (s_ol) {
        s_ol_angle = (s_sector != 0)
                         ? ((float)(s_sector - 1) * SECTOR_RAD + SECTOR_RAD * 0.5f)
                         : 0.0f;
        s_state = FOC_OPEN_LOOP;
    } else {
        s_state = FOC_RUN;
    }

    drv8313_enable(true);
    ESP_LOGI(TAG, "start, iq_ref=%.2f A, mode=%s", s_iq_ref,
             s_ol ? "open-loop" : "closed-loop");
}

void foc_stop(void)
{
    s_state = FOC_IDLE;
    s_iq_ref = 0.0f;
    drv8313_coast();
    ESP_LOGI(TAG, "stop");
}

void foc_clear_fault(void)
{
    if (s_state == FOC_FAULT) {
        s_fault = FAULT_NONE;
        s_state = FOC_IDLE;
        drv8313_coast();
        ESP_LOGI(TAG, "fault cleared");
    }
}

void foc_set_iq(float iq_a)
{
    s_iq_ref = clampf(fabsf(iq_a), 0.0f, IQ_LIMIT_A) * (float)s_dir_cmd;
}

void foc_set_dir(int dir)
{
    s_dir_cmd = (dir < 0) ? -1 : 1;
    foc_set_iq(s_iq_ref);
}

void foc_set_open_loop(bool on)
{
    s_ol = on;
}

void foc_set_ol_hz(float hz)
{
    s_ol_hz = clampf(hz, 0.2f, 100.0f);
}

void foc_set_hall_offset(float deg)
{
    s_hall_offset_deg = clampf(deg, -180.0f, 180.0f);
}

void foc_step(void)
{
    const int64_t now = esp_timer_get_time();

    hall_event_t ev;
    const bool new_edge = hall_take_event(&ev);
    const bool hall_ok = hall_update(now, new_edge, &ev);

    current_sense_read(&s_ia, &s_ib, &s_vbus);

    if (s_state == FOC_FAULT) {
        return;
    }
    if (s_state == FOC_IDLE) {
        drv8313_set_pwm3(0.5f, 0.5f, 0.5f);
        return;
    }

    if (drv8313_faulted()) {
        enter_fault(FAULT_DRV);
        return;
    }
    if (s_vbus < VBUS_MIN_V || s_vbus > VBUS_MAX_V) {
        enter_fault(FAULT_UNDER_VOLTAGE);
        return;
    }

    float theta;
    if (s_state == FOC_OPEN_LOOP) {
        s_ol_angle = wrap_angle(s_ol_angle + TWO_PI_F * s_ol_hz * FOC_DT);
        theta = s_ol_angle;
    } else {
        if (!hall_ok) {
            enter_fault(FAULT_HALL);
            return;
        }
        theta = s_angle;
    }

    /* 三相电流 -> Clarke -> Park */
    const float ic = -s_ia - s_ib;
    const float ialpha = s_ia;
    const float ibeta = (s_ia + 2.0f * s_ib) * 0.57735027f;
    const float cs = cosf(theta);
    const float sn = sinf(theta);
    s_id = ialpha * cs + ibeta * sn;
    s_iq = -ialpha * sn + ibeta * cs;

    if (sqrtf(s_id * s_id + s_iq * s_iq) > I_FAULT_A ||
        fabsf(s_ia) > I_FAULT_A * 1.5f ||
        fabsf(s_ib) > I_FAULT_A * 1.5f) {
        enter_fault(FAULT_OVER_CURRENT);
        return;
    }
    (void)ic;

    float vd;
    float vq;
    if (s_state == FOC_OPEN_LOOP) {
        vd = 0.0f;
        vq = s_vbus * OL_VOLT_FRAC;
    } else {
        const float vlimit = s_vbus * VOLT_LIMIT_FRAC;
        vd = pi_step(&s_pi_d, 0.0f - s_id, vlimit);
        vq = pi_step(&s_pi_q, s_iq_ref - s_iq, vlimit);
    }

    /* 反 Park，再 SVPWM */
    const float valpha = vd * cs - vq * sn;
    const float vbeta = vd * sn + vq * cs;
    float duty[3];
    svpwm(valpha, vbeta, s_vbus, duty);
    drv8313_set_pwm3(duty[0], duty[1], duty[2]);

    if (s_state == FOC_RUN && fabsf(s_iq_ref) > 0.3f &&
        (now - s_edge_us) > STALL_US) {
        enter_fault(FAULT_STALL);
        return;
    }
}

foc_state_t foc_state(void)
{
    return s_state;
}

const char *foc_state_name(void)
{
    switch (s_state) {
    case FOC_IDLE:
        return "IDLE";
    case FOC_RUN:
        return "RUN";
    case FOC_OPEN_LOOP:
        return "OL";
    case FOC_FAULT:
        return "FAULT";
    default:
        return "?";
    }
}

float foc_iq_ref(void)
{
    return s_iq_ref;
}

float foc_id(void)
{
    return s_id;
}

float foc_iq(void)
{
    return s_iq;
}

float foc_vbus(void)
{
    return s_vbus;
}

float foc_speed_rpm(void)
{
    return s_speed / (float)MOTOR_POLE_PAIRS * 60.0f / TWO_PI_F;
}

float foc_angle_deg(void)
{
    return wrap_angle(s_angle) * RAD2DEG;
}

float foc_hall_offset_deg(void)
{
    return s_hall_offset_deg;
}

uint8_t foc_hall_raw(void)
{
    return (uint8_t)s_last_raw;
}

uint32_t foc_fault_code(void)
{
    return s_fault;
}
