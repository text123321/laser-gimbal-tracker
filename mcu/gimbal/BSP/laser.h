#ifndef __LASER_H
#define __LASER_H

#include <stm32f4xx.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  激光控制引脚初始化
  * @param  无
  * @retval 无
  */
void Laser_Init(void);

/**
  * @brief  打开激光
  * @param  无
  * @retval 无
  */
void Laser_On(void);

/**
  * @brief  关闭激光
  * @param  无
  * @retval 无
  */
void Laser_Off(void);

/**
  * @brief  切换激光状态
  * @param  无
  * @retval 无
  */
void Laser_Toggle(void);

/**
  * @brief  获取激光当前状态
  * @param  无
  * @retval 激光状态: 1-打开, 0-关闭
  */
uint8_t Laser_GetState(void);
void Laser_Task1Timer_Reset(void);
void Laser_Task1Timer_Update(uint16_t elapsed_ms);

#ifdef __cplusplus
}
#endif

#endif /* __LASER_H */
