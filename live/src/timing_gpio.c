#include "timing_gpio.h"
#include "gpio.h"
#include "mxc_device.h"

/* J4-9: P0.19 (vision pipeline latency hook), J4-10: P3.1 (actuator update hook) */
static const mxc_gpio_cfg_t s_vision_pin = {
    MXC_GPIO0, MXC_GPIO_PIN_19, MXC_GPIO_FUNC_OUT,
    MXC_GPIO_PAD_NONE, MXC_GPIO_VSSEL_VDDIOH, MXC_GPIO_DRVSTR_0
};

static const mxc_gpio_cfg_t s_act_pin = {
    MXC_GPIO3, MXC_GPIO_PIN_1, MXC_GPIO_FUNC_OUT,
    MXC_GPIO_PAD_NONE, MXC_GPIO_VSSEL_VDDIOH, MXC_GPIO_DRVSTR_0
};

void timing_gpio_init(void)
{
    MXC_GPIO_Config(&s_vision_pin);
    MXC_GPIO_Config(&s_act_pin);
    MXC_GPIO_OutClr(s_vision_pin.port, s_vision_pin.mask);
    MXC_GPIO_OutClr(s_act_pin.port, s_act_pin.mask);
}

void timing_gpio_set_vision(bool high)
{
    if (high) {
        MXC_GPIO_OutSet(s_vision_pin.port, s_vision_pin.mask);
    } else {
        MXC_GPIO_OutClr(s_vision_pin.port, s_vision_pin.mask);
    }
}

void timing_gpio_set_act(bool high)
{
    if (high) {
        MXC_GPIO_OutSet(s_act_pin.port, s_act_pin.mask);
    } else {
        MXC_GPIO_OutClr(s_act_pin.port, s_act_pin.mask);
    }
}
