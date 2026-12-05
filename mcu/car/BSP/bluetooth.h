#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "stm32f4xx.h"
#include <stdint.h>

#define BT_ENCODER_TOTAL_COUNT  10000U
#define BT_GIMBAL_TOTAL_PULSE   1600U
#define BT_FRAME_TYPE_ENCODER   0x01U
#define BT_FRAME_TYPE_YAW       0x02U
#define BT_FRAME_TYPE_MODE      0x03U

void Bluetooth_Init(void);
void Bluetooth_SendUint16(uint16_t data);
void Bluetooth_SendProgressPulse(uint16_t pulse);
void Bluetooth_SendYawRaw(uint16_t yaw_raw);
void Bluetooth_SendMode(uint16_t mode);
void Bluetooth_SendTestByte(uint8_t data);
uint8_t Bluetooth_GetReceivedByte(uint8_t *data);
uint32_t Bluetooth_GetRxCount(void);
uint16_t Bluetooth_MapEncoderToPulse(int32_t encoder3_total, int32_t encoder4_total);

#endif
