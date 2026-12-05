#include "Delay.h"
#include "oled.h"
#include "openmv.h"
#include "board.h"
#include "Emm_V5.h"
#include "laser.h"
#include "task_key.h"
#include "task.h"
#include "bluetooth.h"
#include "control.h"
float bt_zaw_value = 0.0f;

extern int task;

static void TaskMenu_Update(void);

static void TaskMenu_Show(void)
{
    OLED_Clear();
    OLED_ShowString(1, 1, "TASK MENU");
    OLED_ShowString(2, 1, "CNT:");
    OLED_ShowString(2, 8, "K2 OK");
    OLED_ShowString(3, 1, "1-10 TASK");
    OLED_ShowString(4, 1, "K1:+1 K2:OK");
    TaskMenu_Update();
}

static void TaskMenu_Update(void)
{
    OLED_ShowNum(2, 5, TaskKey_GetKey1Count(), 2);
}










int main(void)
{    uint16_t bt_zaw_raw = 0U;
    uint16_t bt_encoder_pulse = 0U;
	    uint32_t bt_rx_frame_count = 0;
	    uint8_t bt_pair_ok = 0U;
    delay_init();
    board_init();
    TaskKey_Init();
    OpenMV_Init();
    delay_ms(20);
    OLED_Init();
    Laser_Init();
    Bluetooth_Init();
    OLED_Clear();
    delay_ms(20);

//    Emm_V5_En_Control(4, true, false);
//    delay_ms(20);
//    Emm_V5_En_Control(3, true, false);
//    delay_ms(20);

    Task1_Reset();
    TaskMenu_Show();
//	Laser_On();
    while(1)
    {

				if(Bluetooth_GetCarYawRaw(&bt_zaw_raw) != 0U)										//lya
        {
            bt_zaw_value = (float)bt_zaw_raw / 100.0f;
        }

        bt_encoder_pulse = Bluetooth_GetLastProgressPulse();
        bt_rx_frame_count = Bluetooth_GetFrameCount();
        if((bt_pair_ok == 0U) && (bt_rx_frame_count != 0U))
        {
            Bluetooth_SendTestByte(0xA5U);
            bt_pair_ok = 1U;
        }
		if(Bluetooth_GetCarYawRaw(&bt_zaw_raw) != 0U)
		{
			bt_zaw_value = (float)bt_zaw_raw / 100.0f;
		}
		
		
        TaskKey_Update();

        if(task == TASK_MODE_NONE)
        {
            TaskMenu_Update();
            delay_ms(TASK_KEY_SCAN_PERIOD_MS);
            continue;
        }

        if(task == 1)
        {
            Task1_Run();
        }
		if(task == 2)
        {
            Task2_Run();
        }
		if(task == 3)
        {
            Task3_Run();
        }
		if(task == 4)
        {
            Task4_Run();
        }
		if(task == 5)
        {
            Task5_Run();
        }
		if(task == 7)
        {
            Task7_Run();
        }
		if(task == 8)
        {
            Task8_Run();
        }
    }
}
