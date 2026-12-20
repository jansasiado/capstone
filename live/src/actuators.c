#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "actuators.h"
#include "mxc_device.h"
#include "mxc_pins.h"
#include "mxc_sys.h"
#include "nvic_table.h"
#include "gpio.h"
#include "tmr.h"
#include "i2c.h"
#include "i2c_regs.h"
#include "led.h"

/* --------------------------------------------------------------------------
 * Servos: 50 Hz PWM using IBRO (7.3728 MHz) / 8 = 921.6 kHz
 * Period = 20 ms -> 18432 ticks; 1.0 ms = 922 ticks, 2.0 ms = 1843 ticks
 * -------------------------------------------------------------------------- */
#define SERVO_PWM_PERIOD_TICKS  18432U
#define SERVO_MIN_PULSE_TICKS   461U
#define SERVO_MAX_PULSE_TICKS   2028U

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
    uint32_t pan_home = deg_to_ticks(PAN_HOME_DEG);
    uint32_t tilt_home = deg_to_ticks(TILT_HOME_DEG);

    int err = init_servo_timer(MXC_TMR3, &gpio_cfg_tmr3, pan_home);
    if (err != E_NO_ERROR) {
        return err;
    }
    err = init_servo_timer(MXC_TMR4, &gpio_cfg_tmr4, tilt_home);
    if (err != E_NO_ERROR) {
        return err;
    }

    s_last_pan_ticks = pan_home;
    s_last_tilt_ticks = tilt_home;
    return E_NO_ERROR;
}

void servo_set_angles(float pan_deg, float tilt_deg)
{
    pan_deg = clampf(pan_deg, PAN_MIN_DEG, PAN_MAX_DEG);
    tilt_deg = clampf(tilt_deg, TILT_MIN_DEG, TILT_MAX_DEG);

    uint32_t pan_ticks = deg_to_ticks(pan_deg);
    uint32_t tilt_ticks = deg_to_ticks(tilt_deg);

    if (pan_ticks != s_last_pan_ticks) {
        servo_write_pwm(MXC_TMR3, pan_ticks);
        s_last_pan_ticks = pan_ticks;
    }
    if (tilt_ticks != s_last_tilt_ticks) {
        servo_write_pwm(MXC_TMR4, tilt_ticks);
        s_last_tilt_ticks = tilt_ticks;
    }
}

uint32_t servo_us_to_ticks(uint16_t pulse_us)
{
    if (pulse_us < 500U) {
        pulse_us = 500U;
    } else if (pulse_us > 2500U) {
        pulse_us = 2500U;
    }
    /* 7.3728 MHz / 8 = 921.6 kHz -> 0.9216 ticks/us */
    return ((uint32_t)pulse_us * 9216U + 5000U) / 10000U;
}

void servo_set_pulse_us(uint16_t pan_us, uint16_t tilt_us)
{
    uint32_t pan_ticks = servo_us_to_ticks(pan_us);
    uint32_t tilt_ticks = servo_us_to_ticks(tilt_us);

    if (pan_ticks != s_last_pan_ticks) {
        servo_write_pwm(MXC_TMR3, pan_ticks);
        s_last_pan_ticks = pan_ticks;
    }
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

#define OLED_I2C_ERR_MASK                                              \
    (MXC_F_I2C_INTFL0_ARB_ERR | MXC_F_I2C_INTFL0_TO_ERR |              \
     MXC_F_I2C_INTFL0_ADDR_NACK_ERR | MXC_F_I2C_INTFL0_DATA_ERR |      \
     MXC_F_I2C_INTFL0_DNR_ERR | MXC_F_I2C_INTFL0_START_ERR |           \
     MXC_F_I2C_INTFL0_STOP_ERR)

static uint8_t s_oled_fb[OLED_FB_BYTES];
static bool s_oled_present = false;

static uint8_t s_oled_tx_buf[1 + OLED_WIDTH];
static volatile size_t s_oled_tx_len = 0;
static volatile size_t s_oled_tx_idx = 0;
static volatile int s_oled_tx_err = E_NO_ERROR;
static SemaphoreHandle_t s_oled_i2c_sem = NULL;

static void i2c1_oled_isr(void)
{
    uint32_t fl0 = OLED_I2C->intfl0;
    BaseType_t woken = pdFALSE;

    if ((fl0 & OLED_I2C_ERR_MASK) != 0U) {
        OLED_I2C->inten0 = 0;
        OLED_I2C->inten1 = 0;
        OLED_I2C->intfl0 = fl0;
        OLED_I2C->txctrl0 |= MXC_F_I2C_TXCTRL0_FLUSH;
        OLED_I2C->mstctrl |= MXC_F_I2C_MSTCTRL_STOP;
        s_oled_tx_err = E_COMM_ERR;
        if (s_oled_i2c_sem != NULL) {
            xSemaphoreGiveFromISR(s_oled_i2c_sem, &woken);
            portYIELD_FROM_ISR(woken);
        }
        return;
    }

    if (s_oled_tx_idx < s_oled_tx_len) {
        while (s_oled_tx_idx < s_oled_tx_len &&
               !(OLED_I2C->status & MXC_F_I2C_STATUS_TX_FULL)) {
            OLED_I2C->fifo = s_oled_tx_buf[s_oled_tx_idx++];
        }
        OLED_I2C->intfl0 = MXC_F_I2C_INTFL0_TX_THD;
        if (s_oled_tx_idx == s_oled_tx_len) {
            OLED_I2C->mstctrl |= MXC_F_I2C_MSTCTRL_STOP;
            OLED_I2C->inten0 = MXC_F_I2C_INTEN0_STOP | OLED_I2C_ERR_MASK;
        }
        return;
    }

    if ((fl0 & MXC_F_I2C_INTFL0_STOP) != 0U) {
        OLED_I2C->inten0 = 0;
        OLED_I2C->inten1 = 0;
        OLED_I2C->intfl0 = fl0;
        s_oled_tx_err = E_NO_ERROR;
        if (s_oled_i2c_sem != NULL) {
            xSemaphoreGiveFromISR(s_oled_i2c_sem, &woken);
            portYIELD_FROM_ISR(woken);
        }
    }
}

/* Reset and reconfigure I2C1 without calling MXC_I2C_Recover(), which uses
 * MXC_Delay() and can hang once FreeRTOS replaces SysTick_Handler. */
static void oled_recover_bus(void)
{
    NVIC_DisableIRQ(I2C1_IRQn);
    OLED_I2C->inten0 = 0;
    OLED_I2C->inten1 = 0;
    MXC_I2C_Reset(OLED_I2C);
    MXC_SYS_ClockEnable(MXC_SYS_PERIPH_CLOCK_I2C1);
    OLED_I2C->ctrl = MXC_F_I2C_CTRL_EN | MXC_F_I2C_CTRL_MST_MODE;
    MXC_I2C_ClearRXFIFO(OLED_I2C);
    MXC_I2C_ClearTXFIFO(OLED_I2C);
    MXC_I2C_SetTXThreshold(OLED_I2C, 2);
    MXC_I2C_SetRXThreshold(OLED_I2C, 6);
    MXC_I2C_SetFrequency(OLED_I2C, MXC_I2C_FAST_SPEED);
    MXC_I2C_ClearFlags(OLED_I2C, 0x00FFFFFFU, 0x00000007U);
    NVIC_ClearPendingIRQ(I2C1_IRQn);
    NVIC_EnableIRQ(I2C1_IRQn);
}

void oled_rtos_init(void)
{
    if (!s_oled_present || s_oled_i2c_sem != NULL) {
        return;
    }

    s_oled_i2c_sem = xSemaphoreCreateBinary();
    configASSERT(s_oled_i2c_sem != NULL);

    NVIC_SetPriority(I2C1_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    MXC_NVIC_SetVector(I2C1_IRQn, i2c1_oled_isr);
}

static int oled_write_bytes(uint8_t control, const uint8_t *data, size_t len)
{
    if (len > OLED_WIDTH) {
        return E_BAD_PARAM;
    }

    s_oled_tx_buf[0] = control;
    memcpy(&s_oled_tx_buf[1], data, len);

    if (s_oled_i2c_sem == NULL) {
        mxc_i2c_req_t req = {
            .i2c = OLED_I2C,
            .addr = OLED_ADDR,
            .tx_buf = s_oled_tx_buf,
            .tx_len = (unsigned int)(len + 1U),
            .rx_buf = NULL,
            .rx_len = 0,
            .restart = 0,
            .callback = NULL
        };
        return MXC_I2C_MasterTransaction(&req);
    }

    if ((OLED_I2C->status & MXC_F_I2C_STATUS_BUSY) != 0U) {
        oled_recover_bus();
    }

    (void)xSemaphoreTake(s_oled_i2c_sem, 0);

    OLED_I2C->inten0 = 0;
    OLED_I2C->inten1 = 0;
    MXC_I2C_ClearTXFIFO(OLED_I2C);
    MXC_I2C_ClearRXFIFO(OLED_I2C);
    MXC_I2C_ClearFlags(OLED_I2C, 0x00FFFFFFU, 0x00000007U);

    s_oled_tx_len = len + 1U;
    s_oled_tx_idx = 0;
    s_oled_tx_err = E_NO_ERROR;

    taskENTER_CRITICAL();
    OLED_I2C->fifo = (uint32_t)((OLED_ADDR << 1) & ~1U);
    OLED_I2C->mstctrl |= MXC_F_I2C_MSTCTRL_START;
    while (s_oled_tx_idx < s_oled_tx_len &&
           !(OLED_I2C->status & MXC_F_I2C_STATUS_TX_FULL)) {
        OLED_I2C->fifo = s_oled_tx_buf[s_oled_tx_idx++];
    }
    if (s_oled_tx_idx == s_oled_tx_len) {
        OLED_I2C->mstctrl |= MXC_F_I2C_MSTCTRL_STOP;
        OLED_I2C->inten0 = MXC_F_I2C_INTEN0_STOP | OLED_I2C_ERR_MASK;
    } else {
        OLED_I2C->intfl0 = MXC_F_I2C_INTFL0_TX_THD;
        OLED_I2C->inten0 = MXC_F_I2C_INTEN0_TX_THD | OLED_I2C_ERR_MASK;
    }
    taskEXIT_CRITICAL();

    if (xSemaphoreTake(s_oled_i2c_sem, pdMS_TO_TICKS(50)) != pdTRUE) {
        OLED_I2C->inten0 = 0;
        OLED_I2C->inten1 = 0;
        oled_recover_bus();
        return E_TIME_OUT;
    }

    int err = s_oled_tx_err;
    if (err != E_NO_ERROR) {
        oled_recover_bus();
    }
    return err;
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

    err = oled_send_cmds(init_seq, sizeof(init_seq));
    if (err != E_NO_ERROR) {
        s_oled_present = false;
        return err;
    }

    s_oled_present = true;
    (void)oled_render_state(STATE_IDLE, 0);
    return E_NO_ERROR;
}

int oled_render_state(robot_state_t state, uint8_t anim_phase)
{
    if (!s_oled_present) {
        return E_NO_ERROR;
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
    int err = oled_send_cmds(addr_cmds, sizeof(addr_cmds));
    if (err != E_NO_ERROR) {
        return err;
    }

    for (uint8_t page = 0; page < OLED_PAGES; page++) {
        err = oled_write_bytes(0x40, &s_oled_fb[page * OLED_WIDTH], OLED_WIDTH);
        if (err != E_NO_ERROR) {
            return err;
        }
    }

    return E_NO_ERROR;
}
