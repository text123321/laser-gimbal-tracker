#include <stm32f4xx.h>
#include "laser.h"

#define LASER_TASK1_WAIT_MS            850U
#define LASER_TASK1_ON_MS              1500U
#define LASER_TASK1_STATE_WAIT         0U
#define LASER_TASK1_STATE_ON           1U
#define LASER_TASK1_STATE_DONE         2U

static volatile uint8_t Laser_Task1State = LASER_TASK1_STATE_WAIT;
static volatile uint8_t Laser_Task1TimerRunning = 0;
static volatile uint16_t Laser_Task1TimerMs = 0;

static void Laser_Task1TimerHw_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period = 10 - 1;
    TIM_TimeBaseStructure.TIM_Prescaler = 8400 - 1;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM4, DISABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

static void Laser_Task1TimerHw_Stop(void)
{
    TIM_Cmd(TIM4, DISABLE);
    TIM_SetCounter(TIM4, 0);
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    Laser_Task1TimerRunning = 0;
}

static void Laser_Task1TimerHw_Start(void)
{
    if((Laser_Task1State == LASER_TASK1_STATE_DONE) || (Laser_Task1TimerRunning != 0))
    {
        return;
    }

    Laser_Task1TimerMs = 0;
    TIM_SetCounter(TIM4, 0);
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    Laser_Task1TimerRunning = 1;
    TIM_Cmd(TIM4, ENABLE);
}

/**
  * @brief  激光控制引脚初始化
  * @param  无
  * @retval 无
  */
void Laser_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 使能GPIOE时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    /* 配置PE9为推挽输出模式 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;      // 推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;   // 50MHz
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;    // 无上下拉
    GPIO_Init(GPIOE, &GPIO_InitStructure);
    Laser_Off();
    Laser_Task1TimerHw_Init();

    /* 默认关闭激光 */
//    GPIO_ResetBits(GPIOE, GPIO_Pin_9);
}

/**
  * @brief  打开激光
  * @param  无
  * @retval 无
  */
void Laser_On(void)
{
    GPIO_ResetBits(GPIOE, GPIO_Pin_1);
}

/**
  * @brief  关闭激光
  * @param  无
  * @retval 无
  */
void Laser_Off(void)
{
    GPIO_SetBits(GPIOE, GPIO_Pin_1);
}

/**
  * @brief  切换激光状态
  * @param  无
  * @retval 无
  */
void Laser_Toggle(void)
{
    GPIO_ToggleBits(GPIOE, GPIO_Pin_1);
}

/**
  * @brief  获取激光当前状态
  * @param  无
  * @retval 激光状态: 1-打开, 0-关闭
  */
uint8_t Laser_GetState(void)
{
    return (GPIO_ReadOutputDataBit(GPIOE, GPIO_Pin_1) == Bit_SET) ? 1 : 0;
}

void Laser_Task1Timer_Reset(void)
{
    Laser_Task1TimerHw_Stop();
    Laser_Task1State = LASER_TASK1_STATE_WAIT;
    Laser_Task1TimerMs = 0;
    Laser_Off();
}

void Laser_Task1Timer_Update(uint16_t elapsed_ms)
{
    (void)elapsed_ms;
    Laser_Task1TimerHw_Start();
}

void TIM4_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM4, TIM_IT_Update) == RESET)
    {
        return;
    }

    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);

    if(Laser_Task1TimerRunning == 0)
    {
        return;
    }

    Laser_Task1TimerMs++;
    if((Laser_Task1State == LASER_TASK1_STATE_WAIT) && (Laser_Task1TimerMs >= LASER_TASK1_WAIT_MS))
    {
        Laser_On();
        Laser_Task1State = LASER_TASK1_STATE_ON;
        Laser_Task1TimerMs = 0;
    }
    else if((Laser_Task1State == LASER_TASK1_STATE_ON) && (Laser_Task1TimerMs >= LASER_TASK1_ON_MS))
    {
        Laser_Off();
        Laser_Task1State = LASER_TASK1_STATE_DONE;
        Laser_Task1TimerRunning = 0;
        Laser_Task1TimerMs = 0;
        Laser_Task1TimerHw_Stop();
    }
}
