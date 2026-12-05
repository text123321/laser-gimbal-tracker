#include "task.h" 
#include "control.h"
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
#include "bluetooth.h"

#define  run_tine  100
#define  moto_v  350
extern int key1,key2,key3,key4;
extern uint32_t time;
extern int task;
extern int16_t xunji;
int16_t MOTO1,MOTO2;
int16_t moto;
int task1_n=0,task1_flag=1,task1_n_flag=0,task1_que=1;
int turn;
int time_flag;
int time_flag1=1,vvv1;
int time_flag2=1,vvv2;
extern int zhilinflag;
extern int zhilinflag2;
extern int mode;
extern uint8_t task_target_laps ;

void Control(void)
{
//					turn=Angle_Turn (1,0,0, 270,zaw);
//					xunji=0;
//					moto=175;
//					MOTO1=moto+xunji+turn;
//					MOTO2=moto-xunji-turn;
//					Motor_Set(-MOTO1,-MOTO2);
					
	
				if(task_target_laps<=3)
				{
					if(time_flag2==0)
					{
						
						moto=130+vvv2;
						if(vvv2>=50)
						{
							time_flag2=1;
							vvv2=50;
						}
					MOTO1=moto+xunji-turn;
					MOTO2=moto-xunji+turn;
					
					Motor_Set(-MOTO1,-MOTO2);
						if(vvv2>=50)
						{
							time_flag2=1;
							vvv2=0;
						}
					}
					
					if(time_flag2==1)
					{
						

					moto=180;
					MOTO1=moto+xunji-turn;
					MOTO2=moto-xunji+turn;
					
					Motor_Set(-MOTO1,-MOTO2);
					}
				}
				
				if(task_target_laps>=4)
				{
						if(time_flag2==0)
					{
						
						moto=143+vvv2;
						if(vvv2>=50)
						{
							time_flag2=1;
							vvv2=50;
						}
					MOTO1=moto+xunji-turn;
					MOTO2=moto-xunji+turn;
					
					Motor_Set(-MOTO1,-MOTO2);
						if(vvv2>=50)
						{
							time_flag2=1;
							vvv2=0;
						}
					}
					
					if(time_flag2==1)
					{
						

					moto=193;
					MOTO1=moto+xunji-turn;
					MOTO2=moto-xunji+turn;
					
					Motor_Set(-MOTO1,-MOTO2);
					}
				}
//						moto=155;
//					MOTO1=moto+xunji-turn;
//					MOTO2=moto-xunji+turn;
//					
//					Motor_Set(-MOTO1,-MOTO2);
	
	

}
void Control2(void)
{
	
					if(task_target_laps<=3)
					{
					turn=Angle_Turn (6,0,0, 175,zaw);
					xunji=0;
					if(time_flag1==0)
					{
						
						moto=165+vvv1;
						if(vvv1>=50)
						{
							time_flag1=1;
							vvv1=50;
						}
					MOTO1=moto+xunji-turn;
					MOTO2=moto-xunji+turn;
					
					Motor_Set(-MOTO1,-MOTO2);
						if(vvv1>=50)
						{
							time_flag1=1;
							vvv1=0;
						}
					}
					
					if(time_flag1==1)
					{
						

					moto=215;
					MOTO1=moto+xunji-turn;
					MOTO2=moto-xunji+turn;
					
					Motor_Set(-MOTO1,-MOTO2);
					}
				}
					
				
				
				
				
				if(task_target_laps>=4)
				{
					turn=Angle_Turn (6,0,0, 174,zaw);
					xunji=0;
					if(time_flag1==0)
					{
						
						moto=175+vvv1;
						if(vvv1>=50)
						{
							time_flag1=1;
							vvv1=50;
						}
					MOTO1=moto+xunji-turn;
					MOTO2=moto-xunji+turn;
					
					Motor_Set(-MOTO1,-MOTO2);
						if(vvv1>=50)
						{
							time_flag1=1;
							vvv1=0;
						}
					}
					
					if(time_flag1==1)
					{
						

					moto=225;
					MOTO1=moto+xunji-turn;
					MOTO2=moto-xunji+turn;
					
					Motor_Set(-MOTO1,-MOTO2);	
					}
				
				}

}


void task0(void)
{


}
void task1(void)
{
				xunji=Track_Control(10,0,0);
			if(xunji>=40)xunji=40;
			if(xunji<=-40)xunji=-40;
			if(mode==0)
			{
				zhilinflag=0;
				Control();
				if(gray_state.state==0x0000)
				{

						mode=1;
						Bluetooth_SendMode(1U);
				}
			}
			if(mode==1)
			{
//				mode=1000;
				Motor_Set(-35,-135);
				if(zaw>174)
				{
					mode=2;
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
						mode=3;
				}
			}
			if(mode==3)
			{
				Motor_Set(-35,-135);
				if(zaw>278)
				{
					mode=4;	
				}				
			}
			if(mode==4)
			{
				Motor_Set(0,0);
				mode=0;

			}		
			if(mode==1000)
			{
			Motor_Set(0,0);
			}	
			
			
}
void task2(void)
{

}
void task3(void)
{

}

void task4(void)
{

}
void task5(void)
{

}
