/******************************************************************************
 *
 * Copyright (C) 2022-2023 Maxim Integrated Products, Inc. (now owned by
 * Analog Devices, Inc.),
 * Copyright (C) 2023-2024 Analog Devices, Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ******************************************************************************/
#include <string.h>

#include "FreeRTOS.h"
#include "semphr.h"
#include "board.h"
#include "mxc_device.h"
#include "mxc.h"
#include "utils.h"
#include "camera.h"
#include "facedetection.h"
#include "post_process.h"
#include "MAXCAM_Debug.h"
#include "cnn_1.h"

#define S_MODULE_NAME "facedetection"

volatile uint32_t cnn_time; // Stopwatch updated by CNN_ISR

uint8_t frame_compute_avg_luma(const uint8_t *raw, uint32_t w, uint32_t h)
{
    if (raw == NULL || w == 0 || h == 0) {
        return 0;
    }

    uint32_t total_pixels = w * h;
    uint32_t sum = 0;
    uint32_t count = 0;

    for (uint32_t idx = 0; idx < total_pixels; idx += 4) {
        const uint8_t *p = raw + (idx * BYTE_PER_PIXEL);
        uint8_t r = p[0] & 0xF8;
        uint8_t g = (uint8_t)((p[0] << 5) | ((p[1] & 0xE0) >> 3));
        uint8_t b = (uint8_t)(p[1] << 3);
        uint32_t y = (uint32_t)((r * 77U + g * 150U + b * 29U) >> 8);
        sum += y;
        count++;
    }

    return (count > 0) ? (uint8_t)(sum / count) : 0;
}

int face_detect_run_cnn(const uint8_t *raw, SemaphoreHandle_t cnn_done_sem, uint8_t out_box[4],
                        uint32_t *out_ms)
{
    if (raw == NULL || cnn_done_sem == NULL) {
        return -1;
    }

    uint32_t t0 = utils_get_time_ms();

    /* Drain any stale completion token before starting CNN */
    (void)xSemaphoreTake(cnn_done_sem, 0);
    cnn_time = 0;

    // Enable CNN peripheral, enable CNN interrupt, turn on CNN clock (50 MHz div 1)
    cnn_enable(MXC_S_GCR_PCLKDIV_CNNCLKSEL_PCLK, MXC_S_GCR_PCLKDIV_CNNCLKDIV_DIV1);
    cnn_1_init();
    cnn_1_load_weights();
    cnn_1_load_bias();
    cnn_1_configure();
    cnn_start();

    for (int i = 0; i < HEIGHT_DET; i++) {
        const uint8_t *data = raw + ((IMAGE_H - WIDTH_DET) / 2) * IMAGE_W * BYTE_PER_PIXEL;
        data += (((IMAGE_W - HEIGHT_DET) / 2) + i) * BYTE_PER_PIXEL;
        for (int j = 0; j < WIDTH_DET; j++) {
            uint8_t ur = (uint8_t)(data[j * BYTE_PER_PIXEL * IMAGE_W] & 0xF8);
            uint8_t ug = (uint8_t)((data[j * BYTE_PER_PIXEL * IMAGE_W] << 5) |
                                   ((data[j * BYTE_PER_PIXEL * IMAGE_W + 1] & 0xE0) >> 3));
            uint8_t ub = (uint8_t)(data[j * BYTE_PER_PIXEL * IMAGE_W + 1] << 3);
            int8_t r = (int8_t)(ur - 128);
            int8_t g = (int8_t)(ug - 128);
            int8_t b = (int8_t)(ub - 128);

            // Wait for FIFO 0
            while (((*((volatile uint32_t *)0x50000004) & 1)) != 0) {}

            uint32_t number =
                0x00FFFFFF & ((((uint8_t)b) << 16) | (((uint8_t)g) << 8) | ((uint8_t)r));
            *((volatile uint32_t *)0x50000008) = number;
        }
    }

    if (xSemaphoreTake(cnn_done_sem, pdMS_TO_TICKS(500)) != pdTRUE) {
        cnn_disable();
        if (out_ms != NULL) {
            *out_ms = utils_get_time_ms() - t0;
        }
        return -1;
    }

    int detected = post_process_detect(out_box);
    cnn_disable();

    if (out_ms != NULL) {
        *out_ms = utils_get_time_ms() - t0;
    }
    return detected;
}
