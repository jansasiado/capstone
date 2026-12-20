#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "stream_buffer.h"

#include "mxc_device.h"
#include "nvic_table.h"
#include "board.h"
#include "camera.h"
#include "led.h"
#include "cnn_1.h"
#include "facedetection.h"
#include "doze.h"
#include "utils.h"
#include "actuators.h"
#include "timing_gpio.h"
#include "rtos_app.h"

/* Set to 1 to run a repeating pan pulse-width calibration sweep (pauses camera/tracking).
 * Set to 0 for normal tracking operation. */
#ifndef SERVO_CAL_SWEEP
#define SERVO_CAL_SWEEP  0
#endif

/* Set to 1 to lock onto any face in frame (skips doze/eye classifier & alert states).
 * Set to 0 to restore full 6-state doze-detection behaviour. */
#ifndef FACE_TRACK_ONLY
#define FACE_TRACK_ONLY  0
#endif

#define ALERT_MS         2500U
#define IDLE_TIMEOUT_MS  10000U
#define SMUG_DURATION_MS 3000U
#define LOG_BUF_BYTES    512U

/* Per-frame verdicts are wrong about 1 frame in 9 on the held-out test set,
 * so the FSM acts on a vote over the last VOTE_WINDOW classified frames. */
#define VOTE_WINDOW      5U
#define VOTE_MASK        ((1U << VOTE_WINDOW) - 1U)
#define VOTE_ENTER       4      /* asleep votes needed to start the asleep timer */
#define VOTE_STAY        2      /* asleep votes needed to keep it running */
#define NO_FACE_GRACE_MS 1000U  /* a face lost for less than this keeps the timer */

/* External PCIF handler from MSDK camera.c */
extern void camera_irq_handler(void);

/* Synchronization & IPC primitives */
static SemaphoreHandle_t xFrameFreeSem = NULL;
static SemaphoreHandle_t xCnnDoneSem = NULL;
static SemaphoreHandle_t xCnnMutex = NULL;
static SemaphoreHandle_t xLogMutex = NULL;

static QueueHandle_t q_frame_ready = NULL;
static QueueHandle_t q_crop_job = NULL;
static QueueHandle_t q_face_box = NULL;
static QueueHandle_t q_track_mode = NULL;
static QueueHandle_t q_vision_result = NULL;

static EventGroupHandle_t xOutputEvents = NULL;
static StreamBufferHandle_t xLogStreamBuf = NULL;

/* Task handles for notifications & stack high-water telemetry */
static TaskHandle_t h_track = NULL;
static TaskHandle_t h_capture = NULL;
static TaskHandle_t h_detect = NULL;
static TaskHandle_t h_classify = NULL;
static TaskHandle_t h_behaviour = NULL;
static TaskHandle_t h_output = NULL;
static TaskHandle_t h_logger = NULL;

/* --------------------------------------------------------------------------
 * ISRs
 * -------------------------------------------------------------------------- */
static void pcif_rtos_isr(void)
{
    camera_irq_handler();
    if (camera_is_image_rcv() && h_capture != NULL) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(h_capture, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

static void cnn_rtos_isr_cb(void)
{
    if (xCnnDoneSem != NULL) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xSemaphoreGiveFromISR(xCnnDoneSem, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void rtos_app_install_camera_isr(void)
{
    NVIC_SetPriority(PCIF_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    MXC_NVIC_SetVector(PCIF_IRQn, pcif_rtos_isr);
}

/* --------------------------------------------------------------------------
 * Non-blocking multi-task logging via StreamBuffer -> LoggerTask
 * -------------------------------------------------------------------------- */
void app_log(const char *fmt, ...)
{
    if (xLogStreamBuf == NULL || xLogMutex == NULL) {
        return;
    }

    char line[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;
    }
    size_t len = (size_t)n;
    if (len >= sizeof(line)) {
        len = sizeof(line) - 1U;
    }

    if (xSemaphoreTake(xLogMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        (void)xStreamBufferSend(xLogStreamBuf, line, len, 0);
        xSemaphoreGive(xLogMutex);
    }
}

/* --------------------------------------------------------------------------
 * Helpers
 * -------------------------------------------------------------------------- */
static EventBits_t state_to_evt_bit(robot_state_t st)
{
    switch (st) {
    case STATE_IDLE:
        return EVT_STATE_IDLE;
    case STATE_WATCHING:
        return EVT_STATE_WATCHING;
    case STATE_SUSPICIOUS:
        return EVT_STATE_SUSPICIOUS;
    case STATE_MAD:
        return EVT_STATE_MAD;
    case STATE_SMUG:
        return EVT_STATE_SMUG;
    case STATE_TOO_DARK:
        return EVT_STATE_TOO_DARK;
    default:
        return EVT_STATE_IDLE;
    }
}

static const char *state_name(robot_state_t st)
{
    switch (st) {
    case STATE_IDLE:
        return "IDLE";
    case STATE_WATCHING:
        return "WATCH";
    case STATE_SUSPICIOUS:
        return "SUSP";
    case STATE_MAD:
        return "MAD";
    case STATE_SMUG:
        return "SMUG";
    case STATE_TOO_DARK:
        return "DARK";
    default:
        return "?";
    }
}

#if !SERVO_CAL_SWEEP
static float clampf_local(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}
#endif

/* --------------------------------------------------------------------------
 * Task 1: TrackTask (Priority 4 - Highest, 50 Hz periodic via vTaskDelayUntil)
 * -------------------------------------------------------------------------- */
#define TRACK_BOX_STALE_MS 500U

static void vTrackTask(void *pvParameters)
{
    (void)pvParameters;

#if SERVO_CAL_SWEEP
    /* Step outward from neutral (1500 us) in both directions to find min/center/max */
    static const uint16_t cal_us[] = {
        1500U,
        1600U, 1800U, 2000U, 2200U, 2400U,
        1500U,
        1400U, 1200U, 1000U,  800U,  600U
    };
    const size_t n_steps = sizeof(cal_us) / sizeof(cal_us[0]);
    size_t idx = 0;

    app_log("SERVO CAL SWEEP active (pan 600..2400 us, tilt held at 1500 us)\r\n");

    for (;;) {
        uint16_t pan_us = cal_us[idx];
        uint16_t tilt_us = 1500U;

        servo_set_pulse_us(pan_us, tilt_us);
        app_log("CAL PAN: %4u us (%4u ticks) | TILT: %4u us (%4u ticks)\r\n",
                (unsigned)pan_us, (unsigned)servo_us_to_ticks(pan_us),
                (unsigned)tilt_us, (unsigned)servo_us_to_ticks(tilt_us));

        idx = (idx + 1U) % n_steps;
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
#else
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(20); /* 50 Hz */

    float pan_deg = PAN_HOME_DEG;
    float tilt_deg = TILT_HOME_DEG;
    float int_pan = 0.0f;
    float int_tilt = 0.0f;
    float prev_ex = 0.0f;
    float prev_ey = 0.0f;
    uint32_t shake_tick = 0;

    track_mode_msg_t mode_msg = { .mode = FACE_TRACK_ONLY ? TRACK_FOLLOW : TRACK_CENTER };
    face_box_msg_t box_msg = { .valid = 0 };

    servo_set_angles(pan_deg, tilt_deg);

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        (void)xQueuePeek(q_track_mode, &mode_msg, 0);
        (void)xQueuePeek(q_face_box, &box_msg, 0);

        bool box_fresh = box_msg.valid &&
                         ((now_ms() - box_msg.ts_ms) <= TRACK_BOX_STALE_MS);

        if (mode_msg.mode != TRACK_SHAKE_NO) {
            shake_tick = 0;
        }

        switch (mode_msg.mode) {
        case TRACK_FOLLOW:
            if (box_fresh) {
                float cx = 0.5f * (float)(box_msg.box[0] + box_msg.box[2]);
                float cy = 0.5f * (float)(box_msg.box[1] + box_msg.box[3]);
                float ex = (cx - ((float)WIDTH_DET * 0.5f)) / ((float)WIDTH_DET * 0.5f);
                float ey = (cy - ((float)HEIGHT_DET * 0.5f)) / ((float)HEIGHT_DET * 0.5f);

                /* Deadband inside middle region to prevent micro-hunting */
                if (ex > -0.08f && ex < 0.08f) {
                    ex = 0.0f;
                }
                if (ey > -0.08f && ey < 0.08f) {
                    ey = 0.0f;
                }

                int_pan = clampf_local(int_pan + ex * 0.02f, -1.0f, 1.0f);
                int_tilt = clampf_local(int_tilt + ey * 0.02f, -1.0f, 1.0f);

                float d_ex = ex - prev_ex;
                float d_ey = ey - prev_ey;
                prev_ex = ex;
                prev_ey = ey;

                pan_deg -= PAN_DIR_SIGN * (3.5f * ex + 0.4f * int_pan + 0.8f * d_ex);
                tilt_deg += (3.0f * ey + 0.4f * int_tilt + 0.8f * d_ey);
            } else {
                prev_ex = 0.0f;
                prev_ey = 0.0f;
            }
            break;

        case TRACK_SHAKE_NO: {
            /* ~2 Hz triangle wave +/-15 deg around home pan */
            uint32_t phase = shake_tick % 24U; /* 24 * 20 ms = 480 ms */
            float offset = (phase < 12U) ? (-15.0f + 2.5f * (float)phase)
                                         : (15.0f - 2.5f * (float)(phase - 12U));
            pan_deg = PAN_HOME_DEG + offset;
            tilt_deg = TILT_HOME_DEG;
            shake_tick++;
            break;
        }

        case TRACK_CENTER:
            int_pan = 0.0f;
            int_tilt = 0.0f;
            prev_ex = 0.0f;
            prev_ey = 0.0f;
            if (pan_deg < PAN_HOME_DEG - 1.5f) {
                pan_deg += 1.5f;
            } else if (pan_deg > PAN_HOME_DEG + 1.5f) {
                pan_deg -= 1.5f;
            } else {
                pan_deg = PAN_HOME_DEG;
            }
            if (tilt_deg < TILT_HOME_DEG - 1.5f) {
                tilt_deg += 1.5f;
            } else if (tilt_deg > TILT_HOME_DEG + 1.5f) {
                tilt_deg -= 1.5f;
            } else {
                tilt_deg = TILT_HOME_DEG;
            }
            break;

        case TRACK_HOLD:
        default:
            break;
        }

        pan_deg = clampf_local(pan_deg, PAN_MIN_DEG, PAN_MAX_DEG);
        tilt_deg = clampf_local(tilt_deg, TILT_MIN_DEG, TILT_MAX_DEG);

        timing_gpio_set_act(true);
        servo_set_angles(pan_deg, tilt_deg);
        timing_gpio_set_act(false);
    }
#endif
}

/* --------------------------------------------------------------------------
 * Task 2: CaptureTask (Priority 3, Camera DMA ISR driven)
 * -------------------------------------------------------------------------- */
static void vCaptureTask(void *pvParameters)
{
    (void)pvParameters;

#if SERVO_CAL_SWEEP
    for (;;) {
        vTaskDelay(portMAX_DELAY);
    }
#else
    for (;;) {
        (void)xSemaphoreTake(xFrameFreeSem, portMAX_DELAY);

        timing_gpio_set_vision(true);
        (void)ulTaskNotifyTake(pdTRUE, 0); /* Clear stale notification */

        camera_start_capture_image();

        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500)) == 0U) {
            timing_gpio_set_vision(false);
            xSemaphoreGive(xFrameFreeSem);
            app_log("WARN: camera capture timeout\r\n");
            continue;
        }

        uint8_t *raw = NULL;
        uint32_t len = 0, w = 0, h = 0;
        camera_get_image(&raw, &len, &w, &h);

        frame_msg_t msg = {
            .raw = raw,
            .len = len,
            .w = w,
            .h = h,
            .avg_luma = frame_compute_avg_luma(raw, w, h),
            .ts_ms = now_ms()
        };

        if (xQueueSend(q_frame_ready, &msg, portMAX_DELAY) != pdPASS) {
            timing_gpio_set_vision(false);
            xSemaphoreGive(xFrameFreeSem);
        }
    }
#endif
}

/* --------------------------------------------------------------------------
 * Task 3: DetectTask (Priority 2, Face Detection CNN + Post-process)
 * -------------------------------------------------------------------------- */
static void vDetectTask(void *pvParameters)
{
    (void)pvParameters;
    frame_msg_t frame;

    for (;;) {
        if (xQueueReceive(q_frame_ready, &frame, portMAX_DELAY) != pdPASS) {
            continue;
        }

        if (frame.avg_luma < LOW_LIGHT_THRESHOLD) {
            xSemaphoreGive(xFrameFreeSem);
            timing_gpio_set_vision(false);

            face_box_msg_t no_box = { .valid = 0, .ts_ms = now_ms() };
            (void)xQueueOverwrite(q_face_box, &no_box);

            vision_result_t res = {
                .face_detected = 0,
                .too_dark = 1,
                .asleep = 0,
                .asleep_permille = 0,
                .detect_ms = 0,
                .classify_ms = 0,
                .frame_ts_ms = frame.ts_ms
            };
            (void)xQueueSend(q_vision_result, &res, pdMS_TO_TICKS(50));
            continue;
        }

        uint8_t box[4] = { 0 };
        uint32_t detect_ms = 0;

        xSemaphoreTake(xCnnMutex, portMAX_DELAY);
        int found = face_detect_run_cnn(frame.raw, xCnnDoneSem, box, &detect_ms);
        xSemaphoreGive(xCnnMutex);

        face_box_msg_t box_msg = {
            .valid = (found > 0) ? 1U : 0U,
            .ts_ms = now_ms()
        };
        memcpy(box_msg.box, box, sizeof(box));
        (void)xQueueOverwrite(q_face_box, &box_msg);
        if (found > 0) {
            int sum_x = (int)box[0] + (int)box[2];
            int sum_y = (int)box[1] + (int)box[3];
            int cx = sum_x / 2;
            int cy = sum_y / 2;
            int ex_pct = ((sum_x - WIDTH_DET) * 100) / WIDTH_DET;
            int ey_pct = ((sum_y - HEIGHT_DET) * 100) / HEIGHT_DET;
            app_log("BOX (%u,%u)-(%u,%u) c=(%d,%d) e=(%d,%d)%%\r\n",
                    box[0], box[1], box[2], box[3], cx, cy, ex_pct, ey_pct);

#if FACE_TRACK_ONLY
            xSemaphoreGive(xFrameFreeSem);
            timing_gpio_set_vision(false);

            vision_result_t res = {
                .face_detected = 1,
                .too_dark = 0,
                .asleep = 0,
                .asleep_permille = 0,
                .detect_ms = detect_ms,
                .classify_ms = 0,
                .frame_ts_ms = frame.ts_ms
            };
            (void)xQueueSend(q_vision_result, &res, pdMS_TO_TICKS(50));
#else
            crop_job_t job = {
                .raw = frame.raw,
                .frame_ts_ms = frame.ts_ms,
                .detect_ms = detect_ms
            };
            memcpy(job.box, box, sizeof(box));
            if (xQueueSend(q_crop_job, &job, portMAX_DELAY) != pdPASS) {
                xSemaphoreGive(xFrameFreeSem);
                timing_gpio_set_vision(false);
            }
#endif
        } else {
            xSemaphoreGive(xFrameFreeSem);
            timing_gpio_set_vision(false);

            vision_result_t res = {
                .face_detected = 0,
                .too_dark = 0,
                .asleep = 0,
                .asleep_permille = 0,
                .detect_ms = detect_ms,
                .classify_ms = 0,
                .frame_ts_ms = frame.ts_ms
            };
            (void)xQueueSend(q_vision_result, &res, pdMS_TO_TICKS(50));
        }
    }
}

/* --------------------------------------------------------------------------
 * Task 4: ClassifyTask (Priority 2, Doze Classifier CNN)
 * -------------------------------------------------------------------------- */
static void vClassifyTask(void *pvParameters)
{
    (void)pvParameters;
    crop_job_t job;

    for (;;) {
        if (xQueueReceive(q_crop_job, &job, portMAX_DELAY) != pdPASS) {
            continue;
        }

        int permille = 0;
        uint32_t classify_ms = 0;

        xSemaphoreTake(xCnnMutex, portMAX_DELAY);
        int asleep = doze_classify_rtos(job.raw, job.box, xCnnDoneSem, &permille, &classify_ms);
        xSemaphoreGive(xCnnMutex);

        /* Release single camera buffer immediately after reading last crop pixel */
        xSemaphoreGive(xFrameFreeSem);
        timing_gpio_set_vision(false);

        vision_result_t res = {
            .face_detected = (asleep >= 0) ? 1U : 0U,
            .too_dark = 0,
            .asleep = (asleep > 0) ? 1U : 0U,
            .asleep_permille = (int16_t)permille,
            .detect_ms = job.detect_ms,
            .classify_ms = classify_ms,
            .frame_ts_ms = job.frame_ts_ms
        };
        (void)xQueueSend(q_vision_result, &res, pdMS_TO_TICKS(50));
    }
}

/* --------------------------------------------------------------------------
 * Task 5: BehaviourTask (Priority 2, 6-state FSM)
 * -------------------------------------------------------------------------- */
static track_mode_t state_to_track_mode(robot_state_t st)
{
#if FACE_TRACK_ONLY
    (void)st;
    return TRACK_FOLLOW;
#else
    switch (st) {
    case STATE_WATCHING:
    case STATE_SUSPICIOUS:
    case STATE_SMUG:
        return TRACK_FOLLOW;
    case STATE_MAD:
        return TRACK_SHAKE_NO;
    case STATE_TOO_DARK:
        return TRACK_HOLD;
    case STATE_IDLE:
    default:
        return TRACK_CENTER;
    }
#endif
}

static void vBehaviourTask(void *pvParameters)
{
    (void)pvParameters;

#if FACE_TRACK_ONLY
    robot_state_t state = STATE_IDLE;
    robot_state_t prev_state = STATE_IDLE;
    uint32_t frame_count = 0;

    (void)xEventGroupSetBits(xOutputEvents, state_to_evt_bit(state));

    for (;;) {
        vision_result_t res;
        BaseType_t got = xQueueReceive(q_vision_result, &res, pdMS_TO_TICKS(100));
        uint32_t now = now_ms();

        if (got == pdTRUE) {
            frame_count++;
            if (res.too_dark) {
                state = STATE_TOO_DARK;
            } else if (!res.face_detected) {
                state = STATE_IDLE;
            } else {
                state = STATE_WATCHING;
            }

            uint32_t e2e_ms = now - res.frame_ts_ms;
            if (res.too_dark) {
                app_log("[%s] too dark  e2e=%u ms\r\n", state_name(state), (unsigned)e2e_ms);
            } else if (!res.face_detected) {
                app_log("[%s] no face   det=%u ms e2e=%u ms\r\n", state_name(state),
                        (unsigned)res.detect_ms, (unsigned)e2e_ms);
            } else {
                app_log("[%s] face      det=%u ms e2e=%u ms\r\n", state_name(state),
                        (unsigned)res.detect_ms, (unsigned)e2e_ms);
            }

            if ((frame_count % 50U) == 0U) {
                app_log("HWM(words) trk=%u cap=%u det=%u cls=%u beh=%u out=%u log=%u\r\n",
                        (unsigned)uxTaskGetStackHighWaterMark(h_track),
                        (unsigned)uxTaskGetStackHighWaterMark(h_capture),
                        (unsigned)uxTaskGetStackHighWaterMark(h_detect),
                        (unsigned)uxTaskGetStackHighWaterMark(h_classify),
                        (unsigned)uxTaskGetStackHighWaterMark(h_behaviour),
                        (unsigned)uxTaskGetStackHighWaterMark(h_output),
                        (unsigned)uxTaskGetStackHighWaterMark(h_logger));
            }
        }

        track_mode_msg_t tm = { .mode = state_to_track_mode(state) };
        (void)xQueueOverwrite(q_track_mode, &tm);

        if (got == pdTRUE || state != prev_state) {
            (void)xEventGroupClearBits(xOutputEvents, EVT_STATE_MASK);
            (void)xEventGroupSetBits(xOutputEvents, state_to_evt_bit(state));
            prev_state = state;
        }
    }
#else
    robot_state_t state = STATE_IDLE;
    robot_state_t prev_state = STATE_IDLE;
    uint32_t asleep_since = 0;
    uint32_t last_face_ms = now_ms();
    uint32_t smug_until_ms = 0;
    bool was_asleep = false;
    uint8_t vote_hist = 0; /* 1 bit per classified frame, newest in bit 0, 1 = asleep */
    uint32_t frame_count = 0;

    (void)xEventGroupSetBits(xOutputEvents, state_to_evt_bit(state));

    for (;;) {
        vision_result_t res;
        BaseType_t got = xQueueReceive(q_vision_result, &res, pdMS_TO_TICKS(100));
        uint32_t now = now_ms();

        if (got == pdTRUE) {
            frame_count++;
            int votes = -1;
            if (res.too_dark) {
                state = STATE_TOO_DARK;
                was_asleep = false;
                vote_hist = 0;
            } else if (!res.face_detected) {
                /* One missed detection should not restart the asleep timer */
                if ((now - last_face_ms) >= NO_FACE_GRACE_MS) {
                    was_asleep = false;
                    vote_hist = 0;
                }
                if (state == STATE_TOO_DARK || (now - last_face_ms) >= IDLE_TIMEOUT_MS) {
                    state = STATE_IDLE;
                }
            } else {
                last_face_ms = now;
                vote_hist = (uint8_t)((vote_hist << 1) | (res.asleep ? 1U : 0U));
                votes = __builtin_popcount(vote_hist & VOTE_MASK);
                /* Hysteresis: 4 of the last 5 frames to start, fewer than 2 of 5 to stop */
                bool asleep_now = was_asleep ? (votes >= VOTE_STAY) : (votes >= VOTE_ENTER);
                if (asleep_now) {
                    if (!was_asleep) {
                        asleep_since = now;
                        was_asleep = true;
                    }
                    if ((now - asleep_since) >= ALERT_MS) {
                        state = STATE_MAD;
                    } else {
                        state = STATE_SUSPICIOUS;
                    }
                } else {
                    was_asleep = false;
                    if (state == STATE_MAD) {
                        state = STATE_SMUG;
                        smug_until_ms = now + SMUG_DURATION_MS;
                    } else if (state == STATE_SMUG && (int32_t)(now - smug_until_ms) < 0) {
                        state = STATE_SMUG;
                    } else {
                        state = STATE_WATCHING;
                    }
                }
            }

            uint32_t e2e_ms = now - res.frame_ts_ms;
            if (res.too_dark) {
                app_log("[%s] too dark  e2e=%u ms\r\n", state_name(state), (unsigned)e2e_ms);
            } else if (!res.face_detected) {
                app_log("[%s] no face   det=%u ms e2e=%u ms\r\n", state_name(state),
                        (unsigned)res.detect_ms, (unsigned)e2e_ms);
            } else {
                app_log("[%s] %s p=%d.%d%% vote=%d/%u det=%u cls=%u e2e=%u ms%s\r\n",
                        state_name(state), res.asleep ? "ASLEEP" : "awake ",
                        res.asleep_permille / 10, res.asleep_permille % 10, votes,
                        (unsigned)VOTE_WINDOW, (unsigned)res.detect_ms,
                        (unsigned)res.classify_ms, (unsigned)e2e_ms,
                        (state == STATE_MAD) ? " <<< ALERT" : "");
            }

            if ((frame_count % 50U) == 0U) {
                app_log("HWM(words) trk=%u cap=%u det=%u cls=%u beh=%u out=%u log=%u\r\n",
                        (unsigned)uxTaskGetStackHighWaterMark(h_track),
                        (unsigned)uxTaskGetStackHighWaterMark(h_capture),
                        (unsigned)uxTaskGetStackHighWaterMark(h_detect),
                        (unsigned)uxTaskGetStackHighWaterMark(h_classify),
                        (unsigned)uxTaskGetStackHighWaterMark(h_behaviour),
                        (unsigned)uxTaskGetStackHighWaterMark(h_output),
                        (unsigned)uxTaskGetStackHighWaterMark(h_logger));
            }
        } else {
            if (state == STATE_SMUG && (int32_t)(now - smug_until_ms) >= 0) {
                state = STATE_WATCHING;
            }
            if (state != STATE_TOO_DARK && state != STATE_IDLE &&
                (now - last_face_ms) >= IDLE_TIMEOUT_MS) {
                state = STATE_IDLE;
            }
        }

        track_mode_msg_t tm = { .mode = state_to_track_mode(state) };
        (void)xQueueOverwrite(q_track_mode, &tm);

        if (got == pdTRUE || state != prev_state) {
            (void)xEventGroupClearBits(xOutputEvents, EVT_STATE_MASK);
            (void)xEventGroupSetBits(xOutputEvents, state_to_evt_bit(state));
            prev_state = state;
        }
    }
#endif
}

/* --------------------------------------------------------------------------
 * Task 6: OutputTask (Priority 1 - Low, owns I2C1 OLED, buzzer, RGB LEDs)
 * -------------------------------------------------------------------------- */
static void vOutputTask(void *pvParameters)
{
    (void)pvParameters;

    robot_state_t cur_state = STATE_IDLE;
    robot_state_t prev_state = STATE_IDLE;
    uint8_t anim_phase = 0;
    bool oled_dirty = true;
    uint32_t oled_err_count = 0;

    oled_rtos_init();

    for (;;) {
        EventBits_t bits =
            xEventGroupWaitBits(xOutputEvents, EVT_STATE_MASK, pdTRUE, pdFALSE, pdMS_TO_TICKS(50));

        if (bits & EVT_STATE_MAD) {
            cur_state = STATE_MAD;
        } else if (bits & EVT_STATE_TOO_DARK) {
            cur_state = STATE_TOO_DARK;
        } else if (bits & EVT_STATE_SUSPICIOUS) {
            cur_state = STATE_SUSPICIOUS;
        } else if (bits & EVT_STATE_SMUG) {
            cur_state = STATE_SMUG;
        } else if (bits & EVT_STATE_WATCHING) {
            cur_state = STATE_WATCHING;
        } else if (bits & EVT_STATE_IDLE) {
            cur_state = STATE_IDLE;
        }

        anim_phase++;
        bool state_changed = (cur_state != prev_state);
        if (state_changed) {
            timing_gpio_set_act(true);
            prev_state = cur_state;
            oled_dirty = true;
        }

        status_led_set(cur_state, anim_phase);
        buzzer_set(cur_state == STATE_MAD && ((anim_phase % 8U) < 4U));

        if (oled_dirty || (anim_phase % 4U) == 0U) {
            int oled_err = oled_render_state(cur_state, anim_phase);
            if (oled_err == E_NO_ERROR) {
                oled_dirty = false;
                oled_err_count = 0;
            } else {
                oled_dirty = true;
                if ((oled_err_count % 20U) == 0U) {
                    app_log("WARN: OLED render err %d\r\n", oled_err);
                }
                oled_err_count++;
            }
        }

        if (state_changed) {
            timing_gpio_set_act(false);
        }
    }
}

/* --------------------------------------------------------------------------
 * Task 7: LoggerTask (Priority 0 - Lowest, drains StreamBuffer to UART)
 * -------------------------------------------------------------------------- */
static void vLoggerTask(void *pvParameters)
{
    (void)pvParameters;
    uint8_t buf[64];
    mxc_uart_regs_t *console = MXC_UART_GET_UART(CONSOLE_UART);

    for (;;) {
        size_t n = xStreamBufferReceive(xLogStreamBuf, buf, sizeof(buf), portMAX_DELAY);
        if (n > 0U) {
            utils_send_bytes(console, buf, (int)n);
        }
    }
}

/* --------------------------------------------------------------------------
 * FreeRTOS Debug Hooks
 * -------------------------------------------------------------------------- */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    taskDISABLE_INTERRUPTS();
    LED_Off(LED_GREEN);
    LED_Off(LED_BLUE);
    LED_On(LED_RED);
    printf("\r\nFATAL: Stack overflow in task %s\r\n", pcTaskName ? pcTaskName : "?");
    for (;;) {}
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    LED_Off(LED_GREEN);
    LED_Off(LED_BLUE);
    LED_On(LED_RED);
    printf("\r\nFATAL: FreeRTOS malloc failed\r\n");
    for (;;) {}
}

/* --------------------------------------------------------------------------
 * RTOS Initialization & Scheduler Launch
 * -------------------------------------------------------------------------- */
void rtos_app_start(void)
{
    xFrameFreeSem = xSemaphoreCreateBinary();
    xCnnDoneSem = xSemaphoreCreateBinary();
    xCnnMutex = xSemaphoreCreateMutex();
    xLogMutex = xSemaphoreCreateMutex();

    q_frame_ready = xQueueCreate(1, sizeof(frame_msg_t));
    q_crop_job = xQueueCreate(1, sizeof(crop_job_t));
    q_face_box = xQueueCreate(1, sizeof(face_box_msg_t));
    q_track_mode = xQueueCreate(1, sizeof(track_mode_msg_t));
    q_vision_result = xQueueCreate(2, sizeof(vision_result_t));

    xOutputEvents = xEventGroupCreate();
    xLogStreamBuf = xStreamBufferCreate(LOG_BUF_BYTES, 1);

    configASSERT(xFrameFreeSem != NULL);
    configASSERT(xCnnDoneSem != NULL);
    configASSERT(xCnnMutex != NULL);
    configASSERT(xLogMutex != NULL);
    configASSERT(q_frame_ready != NULL);
    configASSERT(q_crop_job != NULL);
    configASSERT(q_face_box != NULL);
    configASSERT(q_track_mode != NULL);
    configASSERT(q_vision_result != NULL);
    configASSERT(xOutputEvents != NULL);
    configASSERT(xLogStreamBuf != NULL);

    /* Single camera frame buffer begins free */
    xSemaphoreGive(xFrameFreeSem);

    /* Register RTOS CNN completion callback */
    cnn_register_isr_cb(cnn_rtos_isr_cb);

    /* Initialize mailboxes */
    face_box_msg_t init_box = { .valid = 0, .ts_ms = 0 };
    track_mode_msg_t init_mode = { .mode = FACE_TRACK_ONLY ? TRACK_FOLLOW : TRACK_CENTER };
    (void)xQueueOverwrite(q_face_box, &init_box);
    (void)xQueueOverwrite(q_track_mode, &init_mode);

    configASSERT(xTaskCreate(vTrackTask, "Track", STACK_TRACK, NULL, PRIO_TRACK, &h_track) == pdPASS);
    configASSERT(xTaskCreate(vCaptureTask, "Capture", STACK_CAPTURE, NULL, PRIO_CAPTURE, &h_capture) == pdPASS);
    configASSERT(xTaskCreate(vDetectTask, "Detect", STACK_DETECT, NULL, PRIO_DETECT, &h_detect) == pdPASS);
    configASSERT(xTaskCreate(vClassifyTask, "Classify", STACK_CLASSIFY, NULL, PRIO_CLASSIFY, &h_classify) == pdPASS);
    configASSERT(xTaskCreate(vBehaviourTask, "Behaviour", STACK_BEHAVIOUR, NULL, PRIO_BEHAVIOUR, &h_behaviour) == pdPASS);
    configASSERT(xTaskCreate(vOutputTask, "Output", STACK_OUTPUT, NULL, PRIO_OUTPUT, &h_output) == pdPASS);
    configASSERT(xTaskCreate(vLoggerTask, "Logger", STACK_LOGGER, NULL, PRIO_LOGGER, &h_logger) == pdPASS);

    app_log("FreeRTOS Desk Robot starting (7 tasks)...\r\n");
    vTaskStartScheduler();

    /* Should never reach here */
    for (;;) {}
}
