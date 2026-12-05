// key.c
#include "key.h"
#include "delay.h"

/* KEY1 selects task 1..5, KEY2 confirms and starts the selected task. */
#define KEY1_PORT   GPIOE
#define KEY1_PIN    GPIO_Pin_2

#define KEY2_PORT   GPIOE
#define KEY2_PIN    GPIO_Pin_3

void Key_Init(void) {
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;

    GPIO_InitStructure.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);
}

/* Active-low key scan with debounce. */
uint8_t Key1_IsPressed(void) {
    if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 0) { // ??????
        delay_ms(20);                                       // ????
        if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 0) {
            while (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 0); // ????
            return 1;
        }
    }
    return 0;
}

uint8_t Key2_IsPressed(void) {
    if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == 0) {
        delay_ms(20);
        if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == 0) {
            while (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == 0);
            return 1;
        }
    }
    return 0;
}

uint8_t Key3_IsPressed(void) {
    return 0;
}

uint8_t Key4_IsPressed(void) {
    return 0;
}
