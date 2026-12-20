#ifndef ACTUATORS_H_
#define ACTUATORS_H_

#include <stdbool.h>
#include <stdint.h>
#include "rtos_app.h"

/* Software servo limits (Requirement R6) */
#define PAN_MIN_DEG   0.0f
#define PAN_MAX_DEG   180.0f
#define PAN_HOME_DEG  90.0f
#define PAN_DIR_SIGN  -1.0f /* Set to -1.0f if pan moves opposite to face offset */

#define TILT_MIN_DEG  45.0f
#define TILT_MAX_DEG  135.0f
#define TILT_HOME_DEG 90.0f

/* TrackTask-owned servo PWM (MXC_TMR3 -> P1.6, MXC_TMR4 -> P2.4) */
int servo_init(void);
void servo_set_angles(float pan_deg, float tilt_deg);
uint32_t servo_us_to_ticks(uint16_t pulse_us);
void servo_set_pulse_us(uint16_t pan_us, uint16_t tilt_us);

/* OutputTask-owned peripherals (I2C1 SSD1306 OLED, P2.3 buzzer, RGB LEDs) */
int oled_init(void);
void oled_rtos_init(void);
int oled_render_state(robot_state_t state, uint8_t anim_phase);

void buzzer_init(void);
void buzzer_set(bool on);

void status_led_set(robot_state_t state, uint8_t anim_phase);

#endif /* ACTUATORS_H_ */
