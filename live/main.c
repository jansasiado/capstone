/*
 * Desk Robot - FreeRTOS LIVE doze & tracking firmware (MAX78000FTHR).
 * 7-task RMS architecture:
 *   TrackTask (P4) -> CaptureTask (P3) -> DetectTask (P2) -> ClassifyTask (P2)
 *   -> BehaviourTask (P2) -> OutputTask (P1) / LoggerTask (P0)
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
#include "MAXCAM_Debug.h"
#include "facedetection.h"
#include "actuators.h"
#include "timing_gpio.h"
#include "rtos_app.h"

#define CONSOLE_BAUD 115200

mxc_uart_regs_t *CommUart;

int main(void)
{
    int error, dma_channel;
    mxc_uart_regs_t *ConsoleUart;

    MXC_Delay(MXC_DELAY_SEC(4)); // window for the debugger to connect after reset (flashing)

    MXC_Delay(200000);           // wait for the PMIC 1.8 V rail
    Camera_Power(POWER_ON);
    MXC_ICC_Enable(MXC_ICC0);
    MXC_SYS_Clock_Select(MXC_SYS_CLOCK_IPO); // 100 MHz
    SystemCoreClockUpdate();

    ConsoleUart = MXC_UART_GET_UART(CONSOLE_UART);
    if ((error = MXC_UART_Init(ConsoleUart, CONSOLE_BAUD, MXC_UART_IBRO_CLK)) != E_NO_ERROR) {
        return error;
    }
    PR_INFO("\n\nDesk Robot FreeRTOS firmware");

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
    camera_write_reg(0x11, 0x80); // double PCLK
#ifndef ROTATE_FEATHER_BOARD
    camera_set_vflip(0);
#endif

    /* Peripheral & actuator initialization before starting FreeRTOS scheduler */
    timing_gpio_init();
    if ((error = servo_init()) != E_NO_ERROR) {
        PR_WARN("Servo init error %d", error);
    }
    buzzer_init();
    if (oled_init() != E_NO_ERROR) {
        PR_WARN("OLED not detected on I2C1 (0x3C), continuing without OLED");
    }

    rtos_app_install_camera_isr();
    rtos_app_start();

    PR_ERR("Scheduler exited unexpectedly");
    for (;;) {}
}
