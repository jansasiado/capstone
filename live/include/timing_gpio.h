#ifndef TIMING_GPIO_H_
#define TIMING_GPIO_H_

#include <stdbool.h>

void timing_gpio_init(void);
void timing_gpio_set_vision(bool high);
void timing_gpio_set_act(bool high);

#endif /* TIMING_GPIO_H_ */
