#include "mxc.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "cnn_doze_gen.h"
#include "capture.h"
#include "doze.h"
#include "utils.h"

static int32_t ml_data[CNN_NUM_OUTPUTS];
static q15_t ml_softmax[CNN_NUM_OUTPUTS];
static uint8_t s_crop_row[CROP * 3];

int doze_classify_rtos(const uint8_t *raw, const uint8_t box[4], SemaphoreHandle_t cnn_done_sem,
                       int *asleep_permille, uint32_t *out_ms)
{
    if (raw == NULL || box == NULL || cnn_done_sem == NULL || asleep_permille == NULL) {
        return -1;
    }

    uint32_t t0 = utils_get_time_ms();
    crop_rect_t rect;
    crop_prepare_rect(box, &rect);

    (void)xSemaphoreTake(cnn_done_sem, 0);
    cnn_time = 0;

    // Load the doze network into the accelerator
    cnn_enable(MXC_S_GCR_PCLKDIV_CNNCLKSEL_PCLK, MXC_S_GCR_PCLKDIV_CNNCLKDIV_DIV1);
    cnn_doze_init();
    cnn_doze_load_weights();
    cnn_doze_load_bias();
    cnn_doze_configure();
    cnn_start();

    // Stream the 128x128 crop into FIFO 0, one pixel per word: 0x00BBGGRR, each value pixel-128
    for (int i = 0; i < CROP; i++) {
        crop_row_rect(raw, &rect, i, s_crop_row);
        for (int j = 0; j < CROP; j++) {
            uint32_t r = (uint8_t)(s_crop_row[3 * j] - 128);
            uint32_t g = (uint8_t)(s_crop_row[3 * j + 1] - 128);
            uint32_t b = (uint8_t)(s_crop_row[3 * j + 2] - 128);
            while ((*((volatile uint32_t *)0x50000004) & 1) != 0) {} // wait while FIFO 0 is full
            *((volatile uint32_t *)0x50000008) = (b << 16) | (g << 8) | r;
        }
    }

    if (xSemaphoreTake(cnn_done_sem, pdMS_TO_TICKS(500)) != pdTRUE) {
        cnn_disable();
        if (out_ms != NULL) {
            *out_ms = utils_get_time_ms() - t0;
        }
        return -1;
    }

    cnn_doze_unload((uint32_t *)ml_data);
    cnn_disable();
    softmax_q17p14_q15((const q31_t *)ml_data, CNN_NUM_OUTPUTS, ml_softmax);

    *asleep_permille = (1000 * ml_softmax[1] + 0x4000) >> 15; // class 1 = asleep
    if (out_ms != NULL) {
        *out_ms = utils_get_time_ms() - t0;
    }
    return (ml_softmax[1] > ml_softmax[0]) ? 1 : 0;
}
