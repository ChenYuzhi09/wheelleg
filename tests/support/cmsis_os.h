#ifndef POLICY_TEST_CMSIS_OS_H
#define POLICY_TEST_CMSIS_OS_H
#include <stdint.h>
typedef uint32_t TickType_t;
extern TickType_t policy_test_tick;
void vTaskDelayUntil(TickType_t *wake, TickType_t period);
#define xTaskGetTickCount() (policy_test_tick)
#define pdMS_TO_TICKS(ms) (ms)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#endif
