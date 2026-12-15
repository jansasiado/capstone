#ifndef DOZE_H
#define DOZE_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"

// Run the doze CNN on the current face crop in raw frame using RTOS semaphore synchronization.
// Returns 1 = asleep, 0 = awake, -1 = error/timeout.
// *asleep_permille = asleep probability x 1000.
int doze_classify_rtos(const uint8_t *raw, const uint8_t box[4], SemaphoreHandle_t cnn_done_sem,
                       int *asleep_permille, uint32_t *out_ms);

#endif
