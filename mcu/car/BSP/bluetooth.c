#include "bluetooth.h"

#define BT_FRAME_HEADER_1  0xAAU
#define BT_FRAME_HEADER_2  0x55U
#define BT_BAUDRATE        115200U
extern float zaw;
static uint32_t bt_rx_count = 0;

static uint32_t Bluetooth_Abs32(int32_t value)
{
    return (value < 0) ? (uint32_t)(-value) : (uint32_t)value;
}

void Bluetooth_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    gpio.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate = BT_BAUDRATE;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &usart);

    USART_ClearFlag(USART1, USART_FLAG_TC);
    USART_Cmd(USART1, ENABLE);
}

static void Bluetooth_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, data);
}

void Bluetooth_SendTestByte(uint8_t data)
{
    Bluetooth_SendByte(data);
}

uint8_t Bluetooth_GetReceivedByte(uint8_t *data)
{
    if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) == RESET)
    {
        return 0U;
    }

    if (data != 0)
    {
        *data = (uint8_t)USART_ReceiveData(USART1);
    }
    else
    {
        (void)USART_ReceiveData(USART1);
    }
    bt_rx_count++;

    return 1U;
}

uint32_t Bluetooth_GetRxCount(void)
{
    return bt_rx_count;
}

static void Bluetooth_SendTypedUint16(uint8_t type, uint16_t data)
{
    uint8_t high;
    uint8_t low;
    uint8_t checksum;

    high = (uint8_t)(data >> 8);
    low = (uint8_t)(data & 0xFFU);
    checksum = (uint8_t)(BT_FRAME_HEADER_1 ^ BT_FRAME_HEADER_2 ^ type ^ high ^ low);

    Bluetooth_SendByte(BT_FRAME_HEADER_1);
    Bluetooth_SendByte(BT_FRAME_HEADER_2);
    Bluetooth_SendByte(type);
    Bluetooth_SendByte(high);
    Bluetooth_SendByte(low);
    Bluetooth_SendByte(checksum);
}

void Bluetooth_SendUint16(uint16_t data)
{
    Bluetooth_SendTypedUint16(BT_FRAME_TYPE_YAW, data);
}

void Bluetooth_SendProgressPulse(uint16_t pulse)
{
    if (pulse > BT_GIMBAL_TOTAL_PULSE)
    {
        pulse = BT_GIMBAL_TOTAL_PULSE;
    }

    Bluetooth_SendTypedUint16(BT_FRAME_TYPE_ENCODER, pulse);
}

void Bluetooth_SendYawRaw(uint16_t yaw_raw)
{
    Bluetooth_SendTypedUint16(BT_FRAME_TYPE_YAW, yaw_raw);
}

void Bluetooth_SendMode(uint16_t mode)
{
    Bluetooth_SendTypedUint16(BT_FRAME_TYPE_MODE, mode);
}

uint16_t Bluetooth_MapEncoderToPulse(int32_t encoder3_total, int32_t encoder4_total)
{
    uint32_t encoder_average;
    uint32_t pulse;

    encoder_average = (Bluetooth_Abs32(encoder3_total) + Bluetooth_Abs32(encoder4_total)) / 2U;

    if (encoder_average >= BT_ENCODER_TOTAL_COUNT)
    {
        return BT_GIMBAL_TOTAL_PULSE;
    }

    pulse = (encoder_average * BT_GIMBAL_TOTAL_PULSE + (BT_ENCODER_TOTAL_COUNT / 2U)) / BT_ENCODER_TOTAL_COUNT;
    if (pulse > BT_GIMBAL_TOTAL_PULSE)
    {
        pulse = BT_GIMBAL_TOTAL_PULSE;
    }

    return (uint16_t)pulse;
}
