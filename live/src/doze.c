#include "mxc.h"
#include "camera.h"
#include "cnn_doze_gen.h"
#include "capture.h"
#include "doze.h"

static int32_t ml_data[CNN_NUM_OUTPUTS];
static q15_t ml_softmax[CNN_NUM_OUTPUTS];

int doze_classify(int *asleep_permille)
{
    static uint8_t row[CROP * 3];
    uint8_t *raw;
    uint32_t len, w, h;

    crop_prepare();                          // square the face box (same as the capture firmware)
    camera_get_image(&raw, &len, &w, &h);    // the frame face_detection() just used

    // Load the doze network into the accelerator (face detection used it a moment ago)
    cnn_enable(MXC_S_GCR_PCLKDIV_CNNCLKSEL_PCLK, MXC_S_GCR_PCLKDIV_CNNCLKDIV_DIV1);
    cnn_doze_init();
    cnn_doze_load_weights();
    cnn_doze_load_bias();
    cnn_doze_configure();
    cnn_start();

    // Stream the 128x128 crop into FIFO 0, one pixel per word: 0x00BBGGRR, each value pixel-128
    for (int i = 0; i < CROP; i++) {
        crop_row(raw, i, row);
        for (int j = 0; j < CROP; j++) {
            uint32_t r = (uint8_t)(row[3 * j] - 128);
            uint32_t g = (uint8_t)(row[3 * j + 1] - 128);
            uint32_t b = (uint8_t)(row[3 * j + 2] - 128);
            while ((*((volatile uint32_t *)0x50000004) & 1) != 0) {} // wait while FIFO 0 is full
            *((volatile uint32_t *)0x50000008) = (b << 16) | (g << 8) | r;
        }
    }

    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;      // light sleep only; the CNN interrupt wakes us
    while (cnn_time == 0) {
        __WFI();
    }

    cnn_doze_unload((uint32_t *)ml_data);
    cnn_disable();
    softmax_q17p14_q15((const q31_t *)ml_data, CNN_NUM_OUTPUTS, ml_softmax);

    *asleep_permille = (1000 * ml_softmax[1] + 0x4000) >> 15;   // class 1 = asleep
    return ml_softmax[1] > ml_softmax[0];
}
