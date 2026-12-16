#ifndef RTOS_APP_H_
#define RTOS_APP_H_

#include <stdint.h>
#include <stddef.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "stream_buffer.h"

/* Monotonic milliseconds from the FreeRTOS tick (configTICK_RATE_HZ = 1000).
 * Used instead of the RTC-based utils_get_time_ms(), which reads seconds and
 * sub-seconds separately and can come out 1 s behind. With unsigned
 * differences that wrapped to ~4e9 and passed ALERT_MS / IDLE_TIMEOUT_MS. */
static inline uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* Rate Monotonic Scheduling (RMS) task priorities */
#define PRIO_TRACK      4
#define PRIO_CAPTURE    3
#define PRIO_DETECT     2
#define PRIO_CLASSIFY   2
#define PRIO_BEHAVIOUR  2
#define PRIO_OUTPUT     1
#define PRIO_LOGGER     0

/* Task stack sizes in StackType_t (4-byte words) */
#define STACK_TRACK     256   /* 1.0 KB */
#define STACK_CAPTURE   256   /* 1.0 KB */
#define STACK_DETECT    640   /* 2.5 KB */
#define STACK_CLASSIFY  640   /* 2.5 KB */
#define STACK_BEHAVIOUR 384   /* 1.5 KB */
#define STACK_OUTPUT    384   /* 1.5 KB */
#define STACK_LOGGER    384   /* 1.5 KB */

/* Output EventGroup bits */
#define EVT_STATE_IDLE       (1U << 0)
#define EVT_STATE_WATCHING   (1U << 1)
#define EVT_STATE_SUSPICIOUS (1U << 2)
#define EVT_STATE_MAD        (1U << 3)
#define EVT_STATE_SMUG       (1U << 4)
#define EVT_STATE_TOO_DARK   (1U << 5)
#define EVT_STATE_MASK       (0x3FU)

/* Behaviour FSM states */
typedef enum {
    STATE_IDLE = 0,
    STATE_WATCHING,
    STATE_SUSPICIOUS,
    STATE_MAD,
    STATE_SMUG,
    STATE_TOO_DARK
} robot_state_t;

/* Head tracking actuator modes */
typedef enum {
    TRACK_CENTER = 0,
    TRACK_FOLLOW,
    TRACK_SHAKE_NO,
    TRACK_HOLD
} track_mode_t;

/* CaptureTask -> DetectTask */
typedef struct {
    uint8_t *raw;
    uint32_t len;
    uint32_t w;
    uint32_t h;
    uint8_t avg_luma;
    uint32_t ts_ms;
} frame_msg_t;

/* DetectTask -> TrackTask mailbox (depth 1, overwritten) */
typedef struct {
    uint8_t valid;
    uint8_t box[4]; /* x1, y1, x2, y2 */
    uint32_t ts_ms;
} face_box_msg_t;

/* DetectTask -> ClassifyTask */
typedef struct {
    uint8_t *raw;
    uint8_t box[4];
    uint32_t frame_ts_ms;
    uint32_t detect_ms;
} crop_job_t;

/* DetectTask / ClassifyTask -> BehaviourTask */
typedef struct {
    uint8_t face_detected;
    uint8_t too_dark;
    uint8_t asleep;
    int16_t asleep_permille;
    uint32_t detect_ms;
    uint32_t classify_ms;
    uint32_t frame_ts_ms;
} vision_result_t;

/* BehaviourTask -> TrackTask mailbox (depth 1, overwritten) */
typedef struct {
    track_mode_t mode;
} track_mode_msg_t;

void rtos_app_install_camera_isr(void);
void rtos_app_start(void);
void app_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif /* RTOS_APP_H_ */
