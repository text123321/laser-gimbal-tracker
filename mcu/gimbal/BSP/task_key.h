#ifndef __TASK_KEY_H
#define __TASK_KEY_H

#include "stm32f4xx.h"
#include <stdint.h>

#define TASK_MODE_NONE                 0U
#define TASK_MODE_1                    1U
#define TASK_MODE_2                    2U
#define TASK_MODE_3                    3U
#define TASK_MODE_4                    4U
#define TASK_MODE_5                    5U
#define TASK_MODE_6                    6U
#define TASK_MODE_7                    7U
#define TASK_MODE_8                    8U
#define TASK_MODE_9                    9U
#define TASK_MODE_10                   10U
#define TASK_MODE_MAX                  TASK_MODE_10

#define TASK_KEY_SCAN_PERIOD_MS        10U
#define TASK_KEY_DEBOUNCE_MS           20U
#define TASK_KEY1_COUNT_MAX            10U

#define TASK_KEY1_GPIO_PORT            GPIOD
#define TASK_KEY1_GPIO_CLK             RCC_AHB1Periph_GPIOD
#define TASK_KEY1_GPIO_PIN             GPIO_Pin_7
#define TASK_KEY1_ACTIVE_LEVEL         Bit_SET

#define TASK_KEY2_GPIO_PORT            GPIOB
#define TASK_KEY2_GPIO_CLK             RCC_AHB1Periph_GPIOB
#define TASK_KEY2_GPIO_PIN             GPIO_Pin_3
#define TASK_KEY2_ACTIVE_LEVEL         Bit_SET

void TaskKey_Init(void);
void TaskKey_Update(void);
uint8_t TaskKey_GetSelectedMode(void);
uint8_t TaskKey_GetKey1Count(void);
void TaskKey_ResetSelection(void);
extern int task;
#endif
