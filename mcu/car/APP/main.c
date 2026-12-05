#include "Delay.h"
#include "HWT101.h"
#include "UART2.h"
#include "DRV8870.h"
#include "soft_i2c.h"
#include "gray_detection.h"
#include "nchd12.h"
#include "control.h"
#include "oled.h"
#include "usart1.h"
#include "fifo.h"
#include "board.h"
#include "key.h"
#include "menu.h"
#include "task.h" 
#include "Encoder.h"
#include "bluetooth.h"

float zaw; 	//娆ф媺瑙?
float zaw_180;
uint32_t ee;
int key1,key2,key3,key4,task=1;
extern int task1_n,task1_flag,task1_n_flag,task1_que,turn,time_flag;
extern volatile uint32_t time;
 int16_t xunji;
 
 
int mode=0;


int brak_flag;
int timer_daley=0;
int flag=0;
extern int time_flag1,vvv1;
extern int time_flag2,vvv2;
int zhilinflag2;
int zhilinflag;
extern int mode;
int zzz1,zzz2;

static void Task_ResetLapState(void)
{
	zhilinflag = 0;
	zhilinflag2 = 0;
	time_flag1 = 1;
	time_flag2 = 1;
	vvv1 = 0;
	vvv2 = 0;
}

static void Menu_ShowWait(uint8_t selected_task, uint8_t pair_ok, float yaw_value)
{
	OLED_ShowString(1, 1, "TASK:");
	OLED_ShowNum(1, 6, selected_task, 1);
	OLED_ShowString(1, 9, "CNT:");
	OLED_ShowNum(1, 13, pair_ok, 1);
	OLED_ShowString(2, 1, "ZAW:");
	OLED_ShowFNum(2, 5, yaw_value, 5, 2);
	OLED_ShowString(3, 1, "K1 SEL");
	OLED_ShowString(4, 1, "K2 RUN");
}

static void Menu_ShowRun(uint8_t target_laps, uint8_t finished_laps, float yaw_value)
{
	OLED_ShowString(1, 1, "TASK:");
	OLED_ShowNum(1, 6, target_laps, 1);
	OLED_ShowString(1, 9, "LAP:");
	OLED_ShowNum(1, 13, finished_laps, 1);
	OLED_ShowString(2, 1, "ZAW:");
	OLED_ShowFNum(2, 5, yaw_value, 5, 2);
}

	uint8_t task_target_laps = 1U;

int main(void)
{
	
	delay_init();
	Motor_Init();
	TIM6_Init();				//10ms
	HWT101_Init();
	i2c_CheckDevice(0x41);
	Encoder_Init();
	Bluetooth_Init();
	OLED_Init();
	OLED_Clear();
	Key_Init();
	int32_t encoder3_total = 0;
	int32_t encoder4_total = 0;
	int16_t encoder_delta = 0;
	uint32_t debug_start_tick = time;
	uint32_t debug_elapsed_ms = 0;
	uint32_t oled_show_tick = time;
	uint32_t encoder_sample_tick = time;
	uint16_t bt_progress_pulse = 0;
	uint8_t debug_finished = 0;
	float bt_zaw_value = 0.0f;
	uint16_t bt_zaw_raw = 0U;
	uint8_t bt_pair_ok = 0U;
	uint8_t bt_task_started = 0U;
	uint8_t bt_ack_byte = 0U;
	uint32_t bt_send_tick = time;
	uint8_t task_running = 0U;

	uint8_t task_finished_laps = 0U;


	OLED_ShowFNum(3, 5, bt_zaw_value, 5, 2);
	OLED_ShowNum(4, 5, bt_pair_ok, 1);

while(1)
	{   

		bt_zaw_value = zaw;
		if((uint32_t)(time - encoder_sample_tick) >= 2U)
		{
			encoder_sample_tick = time;
			encoder_delta = Read_Speed(3);
			encoder3_total += encoder_delta;
			encoder_delta = Read_Speed(4);
			encoder4_total -= encoder_delta;
			debug_elapsed_ms = (uint32_t)(time - debug_start_tick) * 10U;
			bt_progress_pulse = Bluetooth_MapEncoderToPulse(encoder3_total, encoder4_total);
			bt_zaw_value = zaw;
			if(bt_zaw_value < 0.0f)
			{
				bt_zaw_value = 0.0f;
			}
			else if(bt_zaw_value > 360.0f)
			{
				bt_zaw_value = 360.0f;
			}
			bt_zaw_raw = (uint16_t)(bt_zaw_value * 100.0f + 0.5f);
			Bluetooth_SendProgressPulse(bt_progress_pulse);
			Bluetooth_SendYawRaw(bt_zaw_raw);
			Bluetooth_SendMode((uint16_t)mode);
		}

		if(task_running == 0U)
		{
			if(Key1_IsPressed() != 0U)
			{
				task++;
				if(task > 5)
				{
					task = 1;
				}
				OLED_Clear();
			}
			if(Key2_IsPressed() != 0U)
			{
				task_target_laps = (uint8_t)task;
				task_finished_laps = 0U;
				task_running = 1U;
				mode = 0;
				encoder3_total = 0;
				encoder4_total = 0;
				debug_start_tick = time;
				debug_finished = 0U;
				Task_ResetLapState();
				OLED_Clear();
				Bluetooth_SendMode((uint16_t)mode);
			}
			Motor_Set(0,0);
			Menu_ShowWait((uint8_t)task, bt_pair_ok, bt_zaw_value);
			continue;
		}

		Menu_ShowRun(task_target_laps, task_finished_laps, bt_zaw_value);


			gray_state.state=pca9555_read_bit12(0x20<<1);//通过I2C方式读取12路灰度传感器数据
			gpio_input_check_channel_12_linewidth_10mm();//针对10mm引导线的偏差提取
			gpio_input_check_channel_12_linewidth_20mm();//针对20mm引导线的偏差提取
		
			xunji=Track_Control(10,0,0.1);
			if(xunji>=50)xunji=50;
			if(xunji<=-50)xunji=-50;
			if(mode==0)
			{
				zhilinflag=0;
				
				
				if(zhilinflag2==0)
				{
					time_flag2=0;
					zhilinflag2=1;
		
				}
				
				
				Control();
				if(gray_state.state==0x0000)
				{

						debug_elapsed_ms = (uint32_t)(time - debug_start_tick) * 10U;
						debug_finished = 1U;
						mode=1;
						Bluetooth_SendMode(1U);
				}
			}
			if(mode==1)
			{

				Motor_Set(-35,-145);
				if(zaw>173)
				{
					
					mode=2;
					zzz1=zaw;
				}
			}
			if(mode==2)
			{
				
				if(zhilinflag==0)
				{
					time_flag1=0;
					zhilinflag=1;
		
				}
					
								
				Control2();
				
				if(gray_state.state!=0x0000)
				{
					task_finished_laps++;
					if(task_finished_laps >= task_target_laps)
					{
						mode=1000;
						task_running = 0U;
						Motor_Set(0,0);
						Bluetooth_SendMode(1000U);
						OLED_Clear();
					}
					else
					{
						mode=3;
						Bluetooth_SendMode(3U);
					}
				}
			}
			if(mode==3)
			{
				Motor_Set(-35,-145);
				if(zaw>275)
				{
					mode=0;
					zzz2=zaw;
					Task_ResetLapState();
					Bluetooth_SendMode(0U);
				}
			}

			if(mode==1000)
			{
			Motor_Set(0,0);
			}

			
	}
}





