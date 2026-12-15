/*
 * Desk Robot - LIVE doze test (no SD card, no FaceID).
 * Face detection (cnn_1) -> crop (capture.c) -> doze CNN (cnn_doze.c) on every frame.
 * LED: green = awake, blue = asleep, red = no face. Serial: one line per frame.
 */
#define S_MODULE_NAME "live"

#include <stdio.h>
#include <stdint.h>
#include "board.h"
#include "mxc.h"
#include "mxc_device.h"
#include "mxc_delay.h"
#include "camera.h"
#include "icc.h"
#include "rtc.h"
#include "cnn_1.h"
#include "MAXCAM_Debug.h"
#include "facedetection.h"
#include "post_process.h"
#include "utils.h"
#include "doze.h"

#define CONSOLE_BAUD 115200
#define ALERT_MS 2500   // "dozing" alert after this long asleep without a break

extern volatile uint8_t face_detected;
mxc_uart_regs_t *CommUart;

int main(void)
{
    int error, dma_channel;
    mxc_uart_regs_t *ConsoleUart;

    MXC_Delay(MXC_DELAY_SEC(4)); // window for the debugger to connect after reset (flashing)

    MXC_Delay(200000);           // wait for the PMIC 1.8 V rail
    Camera_Power(POWER_ON);
    MXC_ICC_Enable(MXC_ICC0);
    MXC_SYS_Clock_Select(MXC_SYS_CLOCK_IPO);   // 100 MHz
    SystemCoreClockUpdate();

    ConsoleUart = MXC_UART_GET_UART(CONSOLE_UART);
    if ((error = MXC_UART_Init(ConsoleUart, CONSOLE_BAUD, MXC_UART_IBRO_CLK)) != E_NO_ERROR) {
        return error;
    }
    PR_INFO("\n\nDesk Robot LIVE doze test");

    MXC_RTC_Init(0, 0);
    MXC_RTC_Start();
    MXC_DMA_Init();
    dma_channel = MXC_DMA_AcquireChannel();

    // Camera: identical settings to the capture firmware (the model was trained on these images)
    if ((error = camera_init(CAMERA_FREQ)) != 0) {
        PR_ERR("Camera init error %d", error);
        return error;
    }
    if ((error = camera_setup(IMAGE_XRES, IMAGE_YRES, PIXFORMAT_RGB565, FIFO_FOUR_BYTE, USE_DMA,
                              dma_channel)) != 0) {
        PR_ERR("Camera setup error %d", error);
        return error;
    }
    camera_write_reg(0x11, 0x80);   // double PCLK
#ifndef ROTATE_FEATHER_BOARD
    camera_set_vflip(0);
#endif

    PR_INFO("Green = awake, blue = asleep, red = no face.");
    uint32_t asleep_since = 0;
    int was_asleep = 0;

    while (1) {
        face_detection();

        if (!face_detected) {
            LED_On(LED_RED);
            LED_Off(LED_GREEN);
            LED_Off(LED_BLUE);
            was_asleep = 0;
            PR_INFO("no face");
            continue;
        }
        face_detected = 0;
        LED_Off(LED_RED);

        int permille;
        uint32_t t0 = utils_get_time_ms();
        int asleep = doze_classify(&permille);
        int32_t ms = (int32_t)(utils_get_time_ms() - t0);

        if (asleep) {
            LED_Off(LED_GREEN);
            LED_On(LED_BLUE);
            if (!was_asleep) asleep_since = utils_get_time_ms();
        } else {
            LED_Off(LED_BLUE);
            LED_On(LED_GREEN);
        }
        was_asleep = asleep;
        int32_t asleep_for = asleep ? (int32_t)(utils_get_time_ms() - asleep_since) : 0;

        PR_INFO("%s  p(asleep)=%3d.%d%%  doze CNN %3d ms%s", asleep ? "ASLEEP" : "awake ",
                permille / 10, permille % 10, (int)ms,
                asleep_for > ALERT_MS ? "   <<< DOZING ALERT" : "");
    }
}
