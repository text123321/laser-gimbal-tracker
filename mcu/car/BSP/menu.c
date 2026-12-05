#include "menu.h"
#include "oled.h"
#include "key.h"
#include "sys.h"
#include "key.h"

int Key_Count=0;
//int Key_Num = 0;
int Task_Num=-5;
int i=1;
char OLED_FLAG = 1;
extern int key1,key2,key3,key4;
extern int task;
/******按键1扫描任务********/
//void Key1_Scan(void)
//{
//	static int Time_Count=0;
//	Key_Count = GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_5);
//	if(Key_Count == 1&&Time_Count>5)
//	{//轻触检测
//		Time_Count = 0;
//		i++;
//	}
//	else if(Key_Count == 0&&Time_Count>100)
//	{//长按检测
//		Time_Count = -20000;//松手消抖
//		OLED_FLAG=!OLED_FLAG;
//	}
//	else if(Key_Count==0)
//	{//计数消抖
//		Time_Count++;
//	}
//	else
//	{//初始化计数值
//		Time_Count = 0;
//	}
//	
//}
void Key1_Scan(void)
{

}
void OLED_Show_Task(void)
{
			key1= Key1_IsPressed();
			key2= Key2_IsPressed();
			key3= Key3_IsPressed();
			key4= Key4_IsPressed();
			if(key4)
			{
				OLED_FLAG=1;
				i=1;
				task=1;
				OLED_Clear();
			}
			if(OLED_FLAG == 1)
			{
						if(key1)
						{
							i++;
						}
						else if(key2)
						{
							task = i;
							OLED_FLAG=2;
							OLED_Clear();
						}
						
				if(i==1)
				{
					OLED_ShowString(1,1,"Task1");				
					OLED_ShowString(2,1,"Task2");
					OLED_ShowString(3,1,"Task3");
					OLED_ShowString(4,1,"Task4");
					
					OLED_ShowString(1,8,"Task5");					
					OLED_ShowString(2,8,"Task6");					
					OLED_ShowString(3,8,"Task7");					
					OLED_ShowString(4,8,"Task8");					
					OLED_ShowString(1,6,"<-");
					OLED_Clear();
				}
				else if(i==2)
				{
					OLED_ShowString(1,1,"Task1");				
					OLED_ShowString(2,1,"Task2");
					OLED_ShowString(3,1,"Task3");
					OLED_ShowString(4,1,"Task4");
					
					OLED_ShowString(1,8,"Task5");					
					OLED_ShowString(2,8,"Task6");					
					OLED_ShowString(3,8,"Task7");					
					OLED_ShowString(4,8,"Task8");					
					OLED_ShowString(2,6,"<-");
					OLED_Clear();
					
				}
				else if(i==3)
				{
					OLED_ShowString(1, 1,"Task1");				
					OLED_ShowString(2,1,"Task2");
					OLED_ShowString(3,1,"Task3");
					OLED_ShowString(4,1,"Task4");
					
					OLED_ShowString(1,8,"Task5");					
					OLED_ShowString(2,8,"Task6");					
					OLED_ShowString(3,8,"Task7");					
					OLED_ShowString(4,8,"Task8");					
					OLED_ShowString(3,6,"<-");
					OLED_Clear();
				}
				else if(i==4)
				{
					OLED_ShowString(1, 1,"Task1");				
					OLED_ShowString(2,1,"Task2");
					OLED_ShowString(3,1,"Task3");
					OLED_ShowString(4,1,"Task4");
					
					OLED_ShowString(1,8,"Task5");					
					OLED_ShowString(2,8,"Task6");					
					OLED_ShowString(3,8,"Task7");					
					OLED_ShowString(4,8,"Task8");					
					OLED_ShowString(4,6,"<-");
					OLED_Clear();
				}
					else if(i==5)
				{
					OLED_ShowString(1, 1,"Task1");				
					OLED_ShowString(2,1,"Task2");
					OLED_ShowString(3,1,"Task3");
					OLED_ShowString(4,1,"Task4");
					
					OLED_ShowString(1,8,"Task5");					
					OLED_ShowString(2,8,"Task6");					
					OLED_ShowString(3,8,"Task7");					
					OLED_ShowString(4,8,"Task8");					
					OLED_ShowString(1,13,"<-");
					OLED_Clear();
				}
					else if(i==6)
				{
					OLED_ShowString(1, 1,"Task1");				
					OLED_ShowString(2,1,"Task2");
					OLED_ShowString(3,1,"Task3");
					OLED_ShowString(4,1,"Task4");
					
					OLED_ShowString(1,8,"Task5");					
					OLED_ShowString(2,8,"Task6");					
					OLED_ShowString(3,8,"Task7");					
					OLED_ShowString(4,8,"Task8");					
					OLED_ShowString(2,13,"<-");
					OLED_Clear();
				}
					else if(i==7)
				{
					OLED_ShowString(1, 1,"Task1");				
					OLED_ShowString(2,1,"Task2");
					OLED_ShowString(3,1,"Task3");
					OLED_ShowString(4,1,"Task4");
					
					OLED_ShowString(1,8,"Task5");					
					OLED_ShowString(2,8,"Task6");					
					OLED_ShowString(3,8,"Task7");					
					OLED_ShowString(4,8,"Task8");					
					OLED_ShowString(3,13,"<-");
					OLED_Clear();
				}
					else if(i==8)
				{
					OLED_ShowString(1, 1,"Task1");				
					OLED_ShowString(2,1,"Task2");
					OLED_ShowString(3,1,"Task3");
					OLED_ShowString(4,1,"Task4");
					
					OLED_ShowString(1,8,"Task5");					
					OLED_ShowString(2,8,"Task6");					
					OLED_ShowString(3,8,"Task7");					
					OLED_ShowString(4,8,"Task8");					
					OLED_ShowString(4,13,"<-");
					OLED_Clear();
				}			
				if(OLED_FLAG==2) 
				{
//					OLED_Clear();
					OLED_ShowString(1,1,"Task_Run:");
					OLED_ShowNum(1,9,task,1);
//					i=1;
				}
			}
			
//			else
//			{
//				if(i!=-1){Task_Num = i;i = -1;OLED_Clear();}//任务赋值
//				OLED_ShowString(1,1,"Task_Run:");
//				OLED_ShowNum(1,10,Task_Num,2);
////				OLED_ShowFNum(2, 1, dis, 8,5);
////				OLED_ShowSignedNum(3, 12,Encoder_Lowout, 3);
//				OLED_ShowSignedNum(2, 11,Encoder_S, 2);
//				
//				OLED_ShowString(3, 1, "Roll:");				
//				OLED_ShowSignedNum(3, 6,Roll1, 2);
//				OLED_ShowString(4, 1, "zaw:");	
//				OLED_ShowFNum(4, 5, zaw, 8,5);

			
}
