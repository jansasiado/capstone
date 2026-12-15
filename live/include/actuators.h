#ifndef ACTUATORS_H_
#define ACTUATORS_H_

#include <stdbool.h>
#include <stdint.h>
#include "rtos_app.h"

/* Continuous-rotation 360-degree pan servo tuning (MXC_TMR3 -> P1.6) */
#define PAN_STOP_US      1500.0f /* Neutral stop pulse width in us */
#define PAN_SPAN_US      500.0f  /* +/-500 us around stop (1000..2000 us) */
#define PAN_MAX_SPEED    0.35f   /* Speed clamp in [0.0, 1.0] for smooth tracking */
#define PAN_DIR_SIGN     1.0f    /* Set to -1.0f if pan moves opposite to face offset */
#define PAN_EST_MAX_DPS  180.0f  /* Estimated full-speed deg/s for soft travel limit */
#define PAN_SOFT_MIN_DEG -90.0f  /* Dead-reckoned min pan angle from boot home (R6) */
#define PAN_SOFT_MAX_DEG 90.0f   /* Dead-reckoned max pan angle from boot home (R6) */

/* Positional 180-degree tilt servo limits (Requirement R6, MXC_TMR4 -> P2.4) */
#define TILT_MIN_DEG     45.0f
#define TILT_MAX_DEG     135.0f
#define TILT_HOME_DEG    90.0f

/* TrackTask-owned servo PWM */
int servo_init(void);
void servo_set_pan_velocity(float speed);
void servo_set_tilt_angle(float tilt_deg);

/* OutputTask-owned peripherals (I2C1 SSD1306 OLED, P2.3 buzzer, RGB LEDs) */
int oled_init(void);
void oled_render_state(robot_state_t state, uint8_t anim_phase);

void buzzer_init(void);
void buzzer_set(bool on);

void status_led_set(robot_state_t state, uint8_t anim_phase);

#endif /* ACTUATORS_H_ */
