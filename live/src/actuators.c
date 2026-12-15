#include <string.h>
#include "actuators.h"
#include "mxc_device.h"
#include "mxc_pins.h"
#include "gpio.h"
#include "tmr.h"
#include "i2c.h"
#include "led.h"

/* --------------------------------------------------------------------------
 * Servos: 50 Hz PWM using IBRO (7.3728 MHz) / 8 = 921.6 kHz
 * Period = 20 ms -> 18432 ticks; 1.0 ms = 922 ticks, 2.0 ms = 1843 ticks
 * -------------------------------------------------------------------------- */
#define SERVO_PWM_PERIOD_TICKS  18432U
#define SERVO_MIN_PULSE_TICKS   922U
#define SERVO_MAX_PULSE_TICKS   1843U

static uint32_t s_last_pan_ticks = 0;
static uint32_t s_last_tilt_ticks = 0;

static float clampf(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static uint32_t us_to_ticks(float us)
{
    return (uint32_t)(us * 0.9216f + 0.5f);
}

static uint32_t deg_to_ticks(float deg)
{
    float frac = deg / 180.0f;
    return SERVO_MIN_PULSE_TICKS +
           (uint32_t)(frac * (float)(SERVO_MAX_PULSE_TICKS - SERVO_MIN_PULSE_TICKS));
}

static void servo_write_pwm(mxc_tmr_regs_t *tmr, uint32_t ticks)
{
    if (ticks > tmr->cmp) {
        ticks = tmr->cmp;
    }
    tmr->pwm = ticks;
    while (!(tmr->intfl & MXC_F_TMR_INTFL_WRDONE_A)) {}
}

static int init_servo_timer(mxc_tmr_regs_t *tmr, const mxc_gpio_cfg_t *pin_cfg, uint32_t init_ticks)
{
    mxc_tmr_cfg_t cfg = {
        .pres = MXC_TMR_PRES_8,
        .mode = MXC_TMR_MODE_PWM,
        .bitMode = MXC_TMR_BIT_MODE_32,
        .clock = MXC_TMR_IBRO_CLK,
        .cmp_cnt = SERVO_PWM_PERIOD_TICKS,
        .pol = 1
    };

    MXC_TMR_Shutdown(tmr);
    int err = MXC_TMR_Init(tmr, &cfg, true);
    if (err != E_NO_ERROR) {
        return err;
    }

    MXC_GPIO_SetVSSEL(pin_cfg->port, MXC_GPIO_VSSEL_VDDIOH, pin_cfg->mask);
    MXC_TMR_SetPWM(tmr, init_ticks);
    MXC_TMR_Start(tmr);
    return E_NO_ERROR;
}

int servo_init(void)
{
    uint32_t pan_stop = us_to_ticks(PAN_STOP_US);
    uint32_t tilt_home = deg_to_ticks(TILT_HOME_DEG);

    int err = init_servo_timer(MXC_TMR3, &gpio_cfg_tmr3, pan_stop);
    if (err != E_NO_ERROR) {
        return err;
    }
    err = init_servo_timer(MXC_TMR4, &gpio_cfg_tmr4, tilt_home);
    if (err != E_NO_ERROR) {
        return err;
    }

    s_last_pan_ticks = pan_stop;
    s_last_tilt_ticks = tilt_home;
    return E_NO_ERROR;
}

void servo_set_pan_velocity(float speed)
{
    speed = clampf(speed, -PAN_MAX_SPEED, PAN_MAX_SPEED);
    if (speed > -0.01f && speed < 0.01f) {
        speed = 0.0f;
    }

    uint32_t pan_ticks = us_to_ticks(PAN_STOP_US + speed * PAN_SPAN_US);
    if (pan_ticks != s_last_pan_ticks) {
        servo_write_pwm(MXC_TMR3, pan_ticks);
        s_last_pan_ticks = pan_ticks;
    }
}

void servo_set_tilt_angle(float tilt_deg)
{
    tilt_deg = clampf(tilt_deg, TILT_MIN_DEG, TILT_MAX_DEG);

    uint32_t tilt_ticks = deg_to_ticks(tilt_deg);
    if (tilt_ticks != s_last_tilt_ticks) {
        servo_write_pwm(MXC_TMR4, tilt_ticks);
        s_last_tilt_ticks = tilt_ticks;
    }
}

/* --------------------------------------------------------------------------
 * Buzzer (P2.3)
 * -------------------------------------------------------------------------- */
static const mxc_gpio_cfg_t s_buzzer_pin = {
    MXC_GPIO2, MXC_GPIO_PIN_3, MXC_GPIO_FUNC_OUT,
    MXC_GPIO_PAD_NONE, MXC_GPIO_VSSEL_VDDIOH, MXC_GPIO_DRVSTR_0
};

void buzzer_init(void)
{
    MXC_GPIO_Config(&s_buzzer_pin);
    MXC_GPIO_OutClr(s_buzzer_pin.port, s_buzzer_pin.mask);
}

void buzzer_set(bool on)
{
    if (on) {
        MXC_GPIO_OutSet(s_buzzer_pin.port, s_buzzer_pin.mask);
    } else {
        MXC_GPIO_OutClr(s_buzzer_pin.port, s_buzzer_pin.mask);
    }
}

/* --------------------------------------------------------------------------
 * On-board RGB status LEDs
 * -------------------------------------------------------------------------- */
void status_led_set(robot_state_t state, uint8_t anim_phase)
{
    switch (state) {
    case STATE_WATCHING:
    case STATE_SMUG:
        LED_Off(LED_RED);
        LED_Off(LED_BLUE);
        LED_On(LED_GREEN);
        break;
    case STATE_SUSPICIOUS:
        LED_Off(LED_RED);
        LED_Off(LED_GREEN);
        LED_On(LED_BLUE);
        break;
    case STATE_MAD:
        LED_Off(LED_GREEN);
        if ((anim_phase & 0x04U) != 0U) {
            LED_On(LED_RED);
            LED_Off(LED_BLUE);
        } else {
            LED_Off(LED_RED);
            LED_On(LED_BLUE);
        }
        break;
    case STATE_IDLE:
    case STATE_TOO_DARK:
    default:
        LED_Off(LED_GREEN);
        LED_Off(LED_BLUE);
        LED_On(LED_RED);
        break;
    }
}

/* --------------------------------------------------------------------------
 * SSD1306 128x64 I2C1 OLED driver (0x3C)
 * -------------------------------------------------------------------------- */
#define OLED_I2C       MXC_I2C1
#define OLED_ADDR      0x3C
#define OLED_WIDTH     128
#define OLED_HEIGHT    64
#define OLED_PAGES     (OLED_HEIGHT / 8)
#define OLED_FB_BYTES  (OLED_WIDTH * OLED_PAGES)

static uint8_t s_oled_fb[OLED_FB_BYTES];
static bool s_oled_present = false;

static int oled_write_bytes(uint8_t control, const uint8_t *data, size_t len)
{
    uint8_t buf[1 + 128];
    if (len > 128) {
        return E_BAD_PARAM;
    }
    buf[0] = control;
    memcpy(&buf[1], data, len);

    mxc_i2c_req_t req = {
        .i2c = OLED_I2C,
        .addr = OLED_ADDR,
        .tx_buf = buf,
        .tx_len = (unsigned int)(len + 1U),
        .rx_buf = NULL,
        .rx_len = 0,
        .restart = 0,
        .callback = NULL
    };
    return MXC_I2C_MasterTransaction(&req);
}

static int oled_send_cmds(const uint8_t *cmds, size_t len)
{
    return oled_write_bytes(0x00, cmds, len);
}

static void fb_set_pixel(int x, int y)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) {
        return;
    }
    s_oled_fb[x + (y >> 3) * OLED_WIDTH] |= (uint8_t)(1U << (y & 7));
}

static void fb_fill_rect(int x, int y, int w, int h)
{
    for (int yy = y; yy < y + h; yy++) {
        for (int xx = x; xx < x + w; xx++) {
            fb_set_pixel(xx, yy);
        }
    }
}

static void fb_draw_line(int x0, int y0, int x1, int y1, int thickness)
{
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = (y1 > y0) ? (y0 - y1) : (y1 - y0);
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        fb_fill_rect(x0, y0, thickness, thickness);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static void draw_eye_pair(int eye_h, int y_center, int pupil_dx, bool angry, bool smug)
{
    const int lx = 26;
    const int rx = 74;
    const int ew = 28;
    int y_top = y_center - (eye_h / 2);

    fb_fill_rect(lx, y_top, ew, eye_h);
    fb_fill_rect(rx, y_top, ew, eye_h);

    if (angry) {
        fb_draw_line(lx - 2, y_top - 8, lx + ew + 2, y_top + 2, 3);
        fb_draw_line(rx - 2, y_top + 2, rx + ew + 2, y_top - 8, 3);
    } else if (smug) {
        fb_fill_rect(lx - 2, y_top - 4, ew + 4, 4);
        fb_fill_rect(rx - 2, y_top - 4, ew + 4, 4);
    }

    (void)pupil_dx;
}

int oled_init(void)
{
    static const uint8_t init_seq[] = {
        0xAE,       /* Display OFF */
        0xD5, 0x80, /* Clock divide */
        0xA8, 0x3F, /* Multiplex 1/64 */
        0xD3, 0x00, /* Display offset 0 */
        0x40,       /* Start line 0 */
        0x8D, 0x14, /* Charge pump ON */
        0x20, 0x00, /* Horizontal addressing mode */
        0xA1,       /* Segment remap */
        0xC8,       /* COM scan dec */
        0xDA, 0x12, /* COM pins */
        0x81, 0xCF, /* Contrast */
        0xD9, 0xF1, /* Pre-charge */
        0xDB, 0x40, /* VCOMH */
        0xA4,       /* Entire display ON resume */
        0xA6,       /* Normal display */
        0xAF        /* Display ON */
    };

    int err = MXC_I2C_Init(OLED_I2C, 1, 0);
    if (err != E_NO_ERROR) {
        s_oled_present = false;
        return err;
    }

    MXC_I2C_SetFrequency(OLED_I2C, MXC_I2C_FAST_SPEED);
    MXC_I2C_SetTimeout(OLED_I2C, 5000);

    err = oled_send_cmds(init_seq, sizeof(init_seq));
    if (err != E_NO_ERROR) {
        s_oled_present = false;
        return err;
    }

    s_oled_present = true;
    oled_render_state(STATE_IDLE, 0);
    return E_NO_ERROR;
}

void oled_render_state(robot_state_t state, uint8_t anim_phase)
{
    if (!s_oled_present) {
        return;
    }

    memset(s_oled_fb, 0, sizeof(s_oled_fb));

    switch (state) {
    case STATE_IDLE:
        /* Sleepy half-closed horizontal bars */
        fb_fill_rect(26, 30, 28, 4);
        fb_fill_rect(74, 30, 28, 4);
        break;
    case STATE_WATCHING:
        /* Periodic quick blink every ~4 s (80 ticks at 20 Hz) */
        if ((anim_phase % 80U) < 3U) {
            draw_eye_pair(4, 32, 0, false, false);
        } else {
            draw_eye_pair(28, 32, 0, false, false);
        }
        break;
    case STATE_SUSPICIOUS:
        draw_eye_pair(10, 32, 0, false, false);
        break;
    case STATE_MAD:
        draw_eye_pair(((anim_phase & 0x04U) != 0U) ? 24 : 18, 34, 0, true, false);
        break;
    case STATE_SMUG:
        draw_eye_pair(14, 34, 0, false, true);
        break;
    case STATE_TOO_DARK:
        /* Hollow bulb / alert outline indicating low light */
        fb_fill_rect(48, 16, 32, 4);
        fb_fill_rect(48, 44, 32, 4);
        fb_fill_rect(48, 16, 4, 32);
        fb_fill_rect(76, 16, 4, 32);
        fb_fill_rect(60, 24, 8, 12);
        break;
    }

    static const uint8_t addr_cmds[] = {
        0x21, 0x00, 0x7F, /* Column 0..127 */
        0x22, 0x00, 0x07  /* Page 0..7 */
    };
    if (oled_send_cmds(addr_cmds, sizeof(addr_cmds)) != E_NO_ERROR) {
        return;
    }

    for (uint8_t page = 0; page < OLED_PAGES; page++) {
        if (oled_write_bytes(0x40, &s_oled_fb[page * OLED_WIDTH], OLED_WIDTH) != E_NO_ERROR) {
            break;
        }
    }
}
