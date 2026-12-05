#include "task.h"
#include "control.h"
#include "Delay.h"
#include "Emm_V5.h"
#include "laser.h"
#include "bluetooth.h"
#include "task_key.h"
#include "oled.h"
#include "openmv.h"

#define TASK1_LOOP_PERIOD_MS           10U
#define TASK1_STOP_ERROR_PX            2
#define TASK7_LASER_ON_DELAY_MS        300U

static uint8_t Task1_ScreenReady = 0;
static uint8_t Task1_StartMoveIssued = 0;
static uint8_t Task1_XSearchIssued = 0;
static uint8_t Task1_TrackingStarted = 0;
static uint8_t Task7_LaserDelayStarted = 0;
static uint8_t Task7_LaserOnIssued = 0;
static uint16_t Task7_LaserDelayMs = 0;
static uint8_t Task8_ScreenReady = 0;
static uint8_t Task8_PairOk = 0;
static uint8_t Task8_FlagErr = 0;
static float Task8_BtYawValue = 0.0f;
static float Task8_YawLast = 0.0f;
static float Task8_YawIntegral = 0.0f;
static float Task8_YawLastError = 0.0f;

static int X_Velz = 100;
static int X_Velf = 100;
static int Y_Velz = 10;
static int Y_Velf = 10;
static int X_Clkz = 5;
static int X_Clkf = 5;
static int Y_Clkz = 3;
static int Y_Clkf = 1;
static int Po_TargetX = 230;
static int Po_TargetY = 285;

static int Po_TargetX_task2 = 236;
static int Po_TargetY_task2 = 288;


//task1
static float Posx_KP = 0.8f;
static float Posx_KI = 0.0f;
static float Posx_KD = 0.1f;
static float Posy_KP = 0.5f;
static float Posy_KI = 0.0f;
static float Posy_KD = 0.1f;

//task2
//static float Posx_KP = 0.8f;  //0.72
//static float Posx_KI = 0.038f;
//static float Posx_KD = 0.07f;
//static float Posy_KP = 0.8f;  //0.75
//static float Posy_KI = 0.058f;
//static float Posy_KD = 0.1f;


static uint16_t AdjustFor_huancnt = 0;

static void Task1_ShowScreen(void)
{
    OLED_Clear();
    OLED_ShowString(1, 1, "T 000,000 F0");
    OLED_ShowString(2, 1, "C 000,000");
    OLED_ShowString(3, 1, "E +000,+000");
    OLED_ShowString(4, 1, "S:WAIT     LIM05");
    OLED_ShowNum(4, 15, TASK1_STOP_ERROR_PX, 2);
    Task1_ScreenReady = 1;
}

static void Task1_UpdateScreen(int target_x, int target_y, int current_x, int current_y, int err_x, int err_y, int flag, char *status)
{
    OLED_ShowNum(1, 3, (uint32_t)target_x, 3);
    OLED_ShowNum(1, 7, (uint32_t)target_y, 3);
    OLED_ShowNum(1, 12, (uint32_t)flag, 1);
    OLED_ShowNum(2, 3, (uint32_t)current_x, 3);
    OLED_ShowNum(2, 7, (uint32_t)current_y, 3);
    OLED_ShowSignedNum(3, 3, err_x, 3);
    OLED_ShowSignedNum(3, 8, err_y, 3);
    OLED_ShowString(4, 3, "         ");
    OLED_ShowString(4, 3, status);
    OLED_ShowString(4, 12, "LIM");
    OLED_ShowNum(4, 15, TASK1_STOP_ERROR_PX, 2);
}


static void Motor_pinxyPos(int x, int y, int Car_ACC)
{
    if(x > 0) { Emm_V5_Pos_Control(4, 1, X_Velz, Car_ACC, x / X_Clkz, 0, 0); delay_ms(1); }
    if(x < 0) { Emm_V5_Pos_Control(4, 0, X_Velf, Car_ACC, -x / X_Clkf, 0, 0); delay_ms(1); }
    if(y > 0) { Emm_V5_Pos_Control(3, 0, Y_Velz, Car_ACC, y / Y_Clkz, 0, 0); delay_ms(1); }
    if(y < 0) { Emm_V5_Pos_Control(3, 1, Y_Velf, Car_ACC, -y / Y_Clkf, 0, 0); delay_ms(1); }
}

static void Car_pinPosyi2(float x, float y, float tagetx, float tagety, int Car_ACC)
{
    static float Integral_x = 0.0f;
    static float Last_errorx = 0.0f;
    static float Integral_y = 0.0f;
    static float Last_errory = 0.0f;
    float errorx;
    float errory;
    int VX;
    int VY;

    errorx = x - tagetx;
    errory = y - tagety;

    Integral_x += errorx;
    if(Integral_x > 100.0f) { Integral_x = 100.0f; }
    if(Integral_x < -100.0f) { Integral_x = -100.0f; }
    VX = (int)(Posx_KP * errorx + Posx_KI * Integral_x + Posx_KD * (errorx - Last_errorx));
    Last_errorx = errorx;

    Integral_y += errory;
    if(Integral_y > 50.0f) { Integral_y = 50.0f; }
    if(Integral_y < -50.0f) { Integral_y = -50.0f; }
    VY = (int)(Posy_KP * errory + Posy_KI * Integral_y + Posy_KD * (errory - Last_errory));
    Last_errory = errory;

    if(errorx > -2.0f && errorx < 2.0f && errory > -2.0f && errory < 2.0f)
    {
        AdjustFor_huancnt++;
    }
    if(AdjustFor_huancnt >= 8)
    {
        VY = 7;
        AdjustFor_huancnt = 0;
        Integral_x = 0.0f;
        Integral_y = 0.0f;
        delay_ms(1);
    }

    if(VX > 100) { VX = 100; }
    if(VY > 100) { VY = 100; }
    if(VX < -100) { VX = -100; }
    if(VY < -100) { VY = -100; }

    Motor_pinxyPos(VX, VY, Car_ACC);
}

void Task1_Reset(void)
{
    Task1_ScreenReady = 0;
    Task1_StartMoveIssued = 0;
    Task1_TrackingStarted = 0;
    AdjustFor_huancnt = 0;
    Laser_Task1Timer_Reset();
}

void Task1_Run(void)  //x轴顺时针 y轴向前走
{
    int ex;
    int ey;

    if(Task1_ScreenReady == 0)
    {
        Task1_ShowScreen();
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "WAIT");
    }

    if(Task1_StartMoveIssued == 0)
    {
        data_received_flag = 0;
        Task1_XSearchIssued = 0;
        Task1_TrackingStarted = 0;
        Laser_Task1Timer_Reset();
        Emm_V5_Pos_Control(3, 0, 100, 100, 220, 0, 0);
        delay_ms(1);
        Task1_StartMoveIssued = 1;
    }

    if((Task1_XSearchIssued == 0) && (data_received_flag == 0))
    {
        Emm_V5_Pos_Control(4, 0, 10, 10, 3200, 0, 0);
        delay_ms(1);
        Task1_XSearchIssued = 1;
    }

    if(data_received_flag == 1)
    {
        if(Task1_TrackingStarted == 0)
        {
            Emm_V5_Stop_Now(4, false);
            delay_ms(1);
            Task1_TrackingStarted = 1;
        }

        Laser_Task1Timer_Update(TASK1_LOOP_PERIOD_MS);
        Car_pinPosyi2(cx, cy, Po_TargetX, Po_TargetY, 50);
        ex = cx - Po_TargetX;
        ey = cy - Po_TargetY;
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "TRACK");

        if((ex >= -TASK1_STOP_ERROR_PX && ex <= TASK1_STOP_ERROR_PX) && (ey >= -TASK1_STOP_ERROR_PX && ey <= TASK1_STOP_ERROR_PX))
        {
            Emm_V5_Pos_Control(4, 0, 0, 0, 0, 0, 0);
            delay_ms(1);
            Emm_V5_Pos_Control(3, 0, 0, 0, 0, 0, 0);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "LOCK");
        }

        if(l == 0)
        {
            Emm_V5_Stop_Now(4, false);
            Emm_V5_Stop_Now(3, false);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "BAD");
        }
    }
    else
    {
        Emm_V5_Stop_Now(4, false);
        Emm_V5_Stop_Now(3, false);
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "NO DATA");
    }

    delay_ms(TASK1_LOOP_PERIOD_MS);
}


void Task2_Run(void)//x轴顺时针 y轴向后走
{
    int ex;
    int ey;

    if(Task1_ScreenReady == 0)
    {
        Task1_ShowScreen();
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "WAIT");
    }

    if(Task1_StartMoveIssued == 0)
    {
        data_received_flag = 0;
        Task1_XSearchIssued = 0;
        Task1_TrackingStarted = 0;
        Laser_Task1Timer_Reset();
        Emm_V5_Pos_Control(3, 1, 100, 100, 220, 0, 0);
        delay_ms(1);
        Task1_StartMoveIssued = 1;
    }

    if((Task1_XSearchIssued == 0) && (data_received_flag == 0))
    {
        Emm_V5_Pos_Control(4, 0, 10, 10, 3200, 0, 0);
        delay_ms(1);
        Task1_XSearchIssued = 1;
    }

    if(data_received_flag == 1)
    {
        if(Task1_TrackingStarted == 0)
        {
            Emm_V5_Stop_Now(4, false);
            delay_ms(1);
            Task1_TrackingStarted = 1;
        }

        Laser_Task1Timer_Update(TASK1_LOOP_PERIOD_MS);
        Car_pinPosyi2(cx, cy, Po_TargetX, Po_TargetY, 50);
        ex = cx - Po_TargetX;
        ey = cy - Po_TargetY;
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "TRACK");

        if((ex >= -TASK1_STOP_ERROR_PX && ex <= TASK1_STOP_ERROR_PX) && (ey >= -TASK1_STOP_ERROR_PX && ey <= TASK1_STOP_ERROR_PX))
        {
            Emm_V5_Pos_Control(4, 0, 0, 0, 0, 0, 0);
            delay_ms(1);
            Emm_V5_Pos_Control(3, 0, 0, 0, 0, 0, 0);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "LOCK");
        }

        if(l == 0)
        {
            Emm_V5_Stop_Now(4, false);
            Emm_V5_Stop_Now(3, false);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "BAD");
        }
    }
    else
    {
        Emm_V5_Stop_Now(4, false);
        Emm_V5_Stop_Now(3, false);
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "NO DATA");
    }

    delay_ms(TASK1_LOOP_PERIOD_MS);
}

void Task3_Run(void)  //x轴逆时针 y轴向前走
{
    int ex;
    int ey;

    if(Task1_ScreenReady == 0)
    {
        Task1_ShowScreen();
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "WAIT");
    }

    if(Task1_StartMoveIssued == 0)
    {
        data_received_flag = 0;
        Task1_XSearchIssued = 0;
        Task1_TrackingStarted = 0;
        Laser_Task1Timer_Reset();
        Emm_V5_Pos_Control(3, 0, 100, 100, 220, 0, 0);
        delay_ms(1);
        Task1_StartMoveIssued = 1;
    }

    if((Task1_XSearchIssued == 0) && (data_received_flag == 0))
    {
        Emm_V5_Pos_Control(4, 1, 10, 10, 3200, 0, 0);
        delay_ms(1);
        Task1_XSearchIssued = 1;
    }

    if(data_received_flag == 1)
    {
        if(Task1_TrackingStarted == 0)
        {
            Emm_V5_Stop_Now(4, false);
            delay_ms(1);
            Task1_TrackingStarted = 1;
        }

        Laser_Task1Timer_Update(TASK1_LOOP_PERIOD_MS);
        Car_pinPosyi2(cx, cy, Po_TargetX, Po_TargetY, 50);
        ex = cx - Po_TargetX;
        ey = cy - Po_TargetY;
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "TRACK");

        if((ex >= -TASK1_STOP_ERROR_PX && ex <= TASK1_STOP_ERROR_PX) && (ey >= -TASK1_STOP_ERROR_PX && ey <= TASK1_STOP_ERROR_PX))
        {
            Emm_V5_Pos_Control(4, 0, 0, 0, 0, 0, 0);
            delay_ms(1);
            Emm_V5_Pos_Control(3, 0, 0, 0, 0, 0, 0);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "LOCK");
        }

        if(l == 0)
        {
            Emm_V5_Stop_Now(4, false);
            Emm_V5_Stop_Now(3, false);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "BAD");
        }
    }
    else
    {
        Emm_V5_Stop_Now(4, false);
        Emm_V5_Stop_Now(3, false);
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "NO DATA");
    }

    delay_ms(TASK1_LOOP_PERIOD_MS);
}

void Task4_Run(void)//x轴顺时针 y轴向后走
{
    int ex;
    int ey;

    if(Task1_ScreenReady == 0)
    {
        Task1_ShowScreen();
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "WAIT");
    }

    if(Task1_StartMoveIssued == 0)
    {
        data_received_flag = 0;
        Task1_XSearchIssued = 0;
        Task1_TrackingStarted = 0;
        Laser_Task1Timer_Reset();
        Emm_V5_Pos_Control(3, 1, 100, 100, 220, 0, 0);
        delay_ms(1);
        Task1_StartMoveIssued = 1;
    }

    if((Task1_XSearchIssued == 0) && (data_received_flag == 0))
    {
        Emm_V5_Pos_Control(4, 1, 10, 10, 3200, 0, 0);
        delay_ms(1);
        Task1_XSearchIssued = 1;
    }

    if(data_received_flag == 1)
    {
        if(Task1_TrackingStarted == 0)
        {
            Emm_V5_Stop_Now(4, false);
            delay_ms(1);
            Task1_TrackingStarted = 1;
        }

        Laser_Task1Timer_Update(TASK1_LOOP_PERIOD_MS);
        Car_pinPosyi2(cx, cy, Po_TargetX, Po_TargetY, 50);
        ex = cx - Po_TargetX;
        ey = cy - Po_TargetY;
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "TRACK");

        if((ex >= -TASK1_STOP_ERROR_PX && ex <= TASK1_STOP_ERROR_PX) && (ey >= -TASK1_STOP_ERROR_PX && ey <= TASK1_STOP_ERROR_PX))
        {
            Emm_V5_Pos_Control(4, 0, 0, 0, 0, 0, 0);
            delay_ms(1);
            Emm_V5_Pos_Control(3, 0, 0, 0, 0, 0, 0);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "LOCK");
        }

        if(l == 0)
        {
            Emm_V5_Stop_Now(4, false);
            Emm_V5_Stop_Now(3, false);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "BAD");
        }
    }
    else
    {
        Emm_V5_Stop_Now(4, false);
        Emm_V5_Stop_Now(3, false);
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "NO DATA");
    }

    delay_ms(TASK1_LOOP_PERIOD_MS);
}


void Task5_Run(void)//x轴顺时针 y轴不动
{
    int ex;
    int ey;

    if(Task1_ScreenReady == 0)
    {
        Task1_ShowScreen();
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "WAIT");
    }

    if(Task1_StartMoveIssued == 0)
    {
        data_received_flag = 0;
        Task1_XSearchIssued = 0;
        Task1_TrackingStarted = 0;
        Laser_Task1Timer_Reset();
//        Emm_V5_Pos_Control(3, 1, 100, 100, 220, 0, 0);
        delay_ms(1);
        Task1_StartMoveIssued = 1;
    }

    if((Task1_XSearchIssued == 0) && (data_received_flag == 0))
    {
        Emm_V5_Pos_Control(4, 1, 10, 10, 3200, 0, 0);
        delay_ms(1);
        Task1_XSearchIssued = 1;
    }

    if(data_received_flag == 1)
    {
        if(Task1_TrackingStarted == 0)
        {
            Emm_V5_Stop_Now(4, false);
            delay_ms(1);
            Task1_TrackingStarted = 1;
        }

        Laser_Task1Timer_Update(TASK1_LOOP_PERIOD_MS);
        Car_pinPosyi2(cx, cy, Po_TargetX, Po_TargetY, 50);
        ex = cx - Po_TargetX;
        ey = cy - Po_TargetY;
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "TRACK");

        if((ex >= -TASK1_STOP_ERROR_PX && ex <= TASK1_STOP_ERROR_PX) && (ey >= -TASK1_STOP_ERROR_PX && ey <= TASK1_STOP_ERROR_PX))
        {
            Emm_V5_Pos_Control(4, 0, 0, 0, 0, 0, 0);
            delay_ms(1);
            Emm_V5_Pos_Control(3, 0, 0, 0, 0, 0, 0);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "LOCK");
        }

        if(l == 0)
        {
            Emm_V5_Stop_Now(4, false);
            Emm_V5_Stop_Now(3, false);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "BAD");
        }
    }
    else
    {
        Emm_V5_Stop_Now(4, false);
        Emm_V5_Stop_Now(3, false);
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "NO DATA");
    }

    delay_ms(TASK1_LOOP_PERIOD_MS);
}




static void Task7_LaserDelay_Reset(void)
{
    Task7_LaserDelayStarted = 0;
    Task7_LaserOnIssued = 0;
    Task7_LaserDelayMs = 0;
    Laser_Off();
}

static void Task7_LaserDelay_Update(void)
{
    if(Task7_LaserOnIssued != 0)
    {
        return;
    }

    if(Task7_LaserDelayStarted == 0)
    {
        Task7_LaserDelayStarted = 1;
        Task7_LaserDelayMs = 0;
        Laser_Off();
    }

    if(Task7_LaserDelayMs < TASK7_LASER_ON_DELAY_MS)
    {
        Task7_LaserDelayMs += TASK1_LOOP_PERIOD_MS;
    }

    if(Task7_LaserDelayMs >= TASK7_LASER_ON_DELAY_MS)
    {
        Laser_On();
        Task7_LaserOnIssued = 1;
    }
}

  int ex;
    int ey;

void Task7_Run(void)  //基础3车不动转靶子
{
  

    if(data_received_flag == 1)
    {
        Task7_LaserDelay_Update();

        Car_pinPosyi2(cx, cy, Po_TargetX_task2, Po_TargetY_task2, 150);
        ex = cx - Po_TargetX_task2;
        ey = cy - Po_TargetY_task2;
        Task1_UpdateScreen(Po_TargetX_task2, Po_TargetY_task2, cx, cy, ex, ey, l, "TRACK");

//        if((ex >= -TASK1_STOP_ERROR_PX && ex <= TASK1_STOP_ERROR_PX) && (ey >= -TASK1_STOP_ERROR_PX && ey <= TASK1_STOP_ERROR_PX))
//        {
//            Emm_V5_Pos_Control(4, 0, 0, 0, 0, 0, 0);
//            delay_ms(1);
//            Emm_V5_Pos_Control(3, 0, 0, 0, 0, 0, 0);
//            Task1_UpdateScreen(Po_TargetX_task2, Po_TargetY_task2, cx, cy, ex, ey, l, "LOCK");
//        }

        if(l == 0)
        {
            Emm_V5_Stop_Now(4, false);
            Emm_V5_Stop_Now(3, false);
            Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, ex, ey, l, "BAD");
        }
    }
    else
    {
        Task7_LaserDelay_Reset();
        Emm_V5_Stop_Now(4, false);
        Emm_V5_Stop_Now(3, false);
        Task1_UpdateScreen(Po_TargetX, Po_TargetY, cx, cy, 0, 0, l, "NO DATA");
    }

    delay_ms(TASK1_LOOP_PERIOD_MS);
}
typedef struct
{
    float Target;
    float Actual;
    float Out;
    float Kp;
    float Ki;
    float Kd;
    float Error0;
    float Error1;
    float ErrorInt;
    float ErrorInt_Max;
    float ErrorInt_Min;
    float OutMax;
    float OutMin;
} Task8_PID_t;

static Task8_PID_t Task8_SpeedX =
{
    249.0f,
    0.0f,
    0.0f,
    0.12f,
    0.002f,
    0.1f,
    0.0f,
    0.0f,
    0.0f,
    1500.0f,
    -1500.0f,
    50.0f,
    -50.0f
};

static Task8_PID_t Task8_SpeedY =
{
    273.0f,
    0.0f,
    0.0f,
    0.16f,
    0.0011f,
    0.05f,
    0.0f,
    0.0f,
    0.0f,
    22000.0f,
    -22000.0f,
    15.0f,
    -15.0f
};

static void Task8_PID_Update(Task8_PID_t *pid)
{
    pid->Error1 = pid->Error0;
    pid->Error0 = pid->Target - pid->Actual;
    pid->ErrorInt += pid->Error0;

    if(pid->ErrorInt > pid->ErrorInt_Max) { pid->ErrorInt = pid->ErrorInt_Max; }
    if(pid->ErrorInt < pid->ErrorInt_Min) { pid->ErrorInt = pid->ErrorInt_Min; }

    pid->Out = pid->Kp * pid->Error0 + pid->Ki * pid->ErrorInt + pid->Kd * (pid->Error0 - pid->Error1);

    if(pid->Out > pid->OutMax) { pid->Out = pid->OutMax; }
    if(pid->Out < pid->OutMin) { pid->Out = pid->OutMin; }
}

static void Task8_PID_Reset(Task8_PID_t *pid)
{
    pid->Out = 0.0f;
    pid->Error0 = 0.0f;
    pid->Error1 = 0.0f;
    pid->ErrorInt = 0.0f;
}

static void Task8_Control_Reset(void)
{
    Task8_PID_Reset(&Task8_SpeedX);
    Task8_PID_Reset(&Task8_SpeedY);
    Task8_YawLast = Task8_BtYawValue;
    Task8_YawIntegral = 0.0f;
    Task8_YawLastError = 0.0f;
}

static uint8_t Task8_KeyClick(GPIO_TypeDef *port, uint16_t pin, uint8_t active_level, uint8_t *last_pressed)
{
    uint8_t pressed;
    uint8_t clicked;

    pressed = (GPIO_ReadInputDataBit(port, pin) == active_level) ? 1U : 0U;
    clicked = ((pressed != 0U) && (*last_pressed == 0U)) ? 1U : 0U;
    *last_pressed = pressed;

    return clicked;
}

static float Task8_Angle_To_Angle(float angle_kp, float angle_ki, float angle_kd)
{
    float error;
    float output;

    error = Task8_BtYawValue - Task8_YawLast;
    while(error > 180.0f)
    {
        error -= 360.0f;
    }
    while(error < -180.0f)
    {
        error += 360.0f;
    }

    Task8_YawIntegral += error;
    output = error * angle_kp + angle_ki * Task8_YawIntegral + angle_kd * (error - Task8_YawLastError);
    Task8_YawLastError = error;
    Task8_YawLast = Task8_BtYawValue;

    return output;
}

static void Task8_MotorSpeed(int motor1, int motor2)
{
    if(motor1 > 0)
    {
        Emm_V5_Vel_Control(4, 0, (uint16_t)motor1, 0, 1);
        delay_ms(2);
    }
    else
    {
        Emm_V5_Vel_Control(4, 1, (uint16_t)(-motor1), 0, 1);
        delay_ms(2);
    }

    if(motor2 > 0)
    {
        Emm_V5_Vel_Control(3, 1, (uint16_t)motor2, 0, 1);
        delay_ms(2);
    }
    else
    {
        Emm_V5_Vel_Control(3, 0, (uint16_t)(-motor2), 0, 1);
        delay_ms(2);
    }

    Emm_V5_Synchronous_motion(0);
    delay_ms(2);
}

static void Task8_ShowScreen(void)
{
    OLED_Clear();
    OLED_ShowString(1, 1, "T8 STOP P0");
    OLED_ShowString(2, 1, "CX000 CY000");
    OLED_ShowString(3, 1, "YAW:+000.00");
    OLED_ShowString(4, 1, "RX00000 T+000");
    Task8_ScreenReady = 1;
}

static void Task8_UpdateBluetooth(void)
{
    uint16_t rx_value;
    uint32_t frame_count;

    if(Bluetooth_GetProgressPulse(&rx_value) != 0U)
    {
        OLED_ShowNum(4, 3, rx_value, 5);
    }
    else
    {
        OLED_ShowNum(4, 3, Bluetooth_GetLastProgressPulse(), 5);
    }

    if(Bluetooth_GetCarYawRaw(&rx_value) != 0U)
    {
        Task8_BtYawValue = (float)rx_value / 100.0f;
    }

    frame_count = Bluetooth_GetFrameCount();
    if((Task8_PairOk == 0U) && (frame_count != 0U))
    {
        Bluetooth_SendTestByte(0xA5U);
        Task8_PairOk = 1U;
    }

    OLED_ShowFNum(3, 5, Task8_BtYawValue, 5, 2);
    OLED_ShowNum(1, 10, Task8_PairOk, 1);
}



extern int cx;
extern int cy;
//float zaw;
//#define PULSE    8.0f  // 1度对应步进脉冲
#define P_YAW        25.0f  // 补偿比例18
//float yaw_kp,yaw_ki,yaw_kd;
#define ALPHA         0.93f  //滤波系数 
float zaw;
int turn;
float errorz,a;
extern float bt_zaw_value;
float Angle_To_Angle(float Angle_KP,float Angle_KI,float Angle_KD)
{ 	
	static float last_zaw = 0.0f;
	static uint8_t has_last_zaw = 0U;
	float output,Integral_z,Last_errorz;

//	if(has_last_zaw == 0U)
//	{
//		last_zaw = bt_zaw_value;
//		has_last_zaw = 1U;
//		errorz = 0.0f;
//		a = 0.0f;
//		return 0.0f;
//	}
	
	errorz = bt_zaw_value - last_zaw;
//	if(errorz>=2)errorz=2;
//	if(errorz<=-2)errorz=-2;
//	turnmax= MaxAbsValue((int)errorz,0);


	
	while(errorz > 180.0f)
	{
		errorz -= 360.0f;
	}
	while(errorz < -180.0f)
	{
		errorz += 360.0f;
	}

	
	Integral_z+=errorz;

//	if((errorz > -0.10f) && (errorz < 0.10f))
//	{
//		errorz = 0.0f;
//		return 0.0f;
//	}

	output = errorz * Angle_KP+Angle_KI*Integral_z+Angle_KD*(errorz-Last_errorz);
	Last_errorz=errorz;
	last_zaw = bt_zaw_value;
	return output;
}


int iflag;

//PID_t speed_x = {	//内环PID结构体变量，定义的时候同时给部分成员赋初值
//	.Kp = 3.1,					//比例项权重
//	.Ki = 0.09,					//积分项权重
//	.Kd = 25,					//微分项权重
//	.ErrorInt_Max = 1500,				//输出限幅的最大值
//	.ErrorInt_Min = -1500,				//输出限幅的最小值	
//	.OutMax = 5,				//输出限幅的最大值
//	.OutMin = -5,				//输出限幅的最小值
//};

//PID_t speed_x = {	//内环PID结构体变量，定义的时候同时给部分成员赋初值
//	.Kp = 0,					//比例项权重
//	.Ki = 0,					//积分项权重
//	.Kd = 0,					//微分项权重
//	.ErrorInt_Max = 1500,				//输出限幅的最大值
//	.ErrorInt_Min = -1500,				//输出限幅的最小值	
//	.OutMax = 5,				//输出限幅的最大值
//	.OutMin = -5,				//输出限幅的最小值
//};

float motorx,motory;

float centerx;
float centery;
 int taget_x=232;
 int taget_y=285;

//PID_t speed_y = {					//内环PID结构体变量，定义的时候同时给部分成员赋初值
//	.Kp = 0.06,					//比例项权重0.09//0.06   acc=0
//	.Ki = 0.0002,					//积分项权重0.001//0.0018
//	.Kd = 0.9,					//微分项权重0.01//0.9
//	.ErrorInt_Max = 22000,				//输出限幅的最大值
//	.ErrorInt_Min = -22000,				//输出限幅的最小值	
//	.OutMax = 15,				//输出限幅的最大值
//	.OutMin = -15,				//输出限幅的最小值
//};

//PID_t speed_y = {					//内环PID结构体变量，定义的时候同时给部分成员赋初值//车定靶子动
//	.Kp = 0.2,					//比例项权重0.09//0.06   acc=0
//	.Ki = 0.0018,					//积分项权重0.001//0.0018
//	.Kd = 0.1,					//微分项权重0.01//0.9
//	.ErrorInt_Max = 22000,				//输出限幅的最大值
//	.ErrorInt_Min = -22000,				//输出限幅的最小值	
//	.OutMax = 15,				//输出限幅的最大值
//	.OutMin = -15,				//输出限幅的最小值
//};

//PID_t speed_x = {	//内环PID结构体变量，定义的时候同时给部分成员赋初值
//	.Kp = 0.20,					//比例项权重0.075//0.12//0.15
//	.Ki = 0.0002,					//积分项权重0.0012//0.002//0.002
//	.Kd = 0.043,					//微分项权重0.0015//0.0015//0.002
//	.ErrorInt_Max = 1500,				//输出限幅的最大值
//	.ErrorInt_Min = -1500,				//输出限幅的最小值	
//	.OutMax = 50,				//输出限幅的最大值
//	.OutMin = -50,				//输出限幅的最小值
//};



//PID_t speed_x = {	//内环PID结构体变量，定义的时候同时给部分成员赋初值
//	.Kp = 0.12,					//比例项权重0.075//0.12//0.15
//	.Ki = 0.002,					//积分项权重0.0012//0.002//0.002
//	.Kd = 0.0015,					//微分项权重0.0015//0.0015//0.002
//	.ErrorInt_Max = 1500,				//输出限幅的最大值
//	.ErrorInt_Min = -1500,				//输出限幅的最小值	
//	.OutMax = 50,				//输出限幅的最大值
//	.OutMin = -50,				//输出限幅的最小值
//};

//PID_t speed_y = {					//静止
//	.Kp = 0.16,					//比例项权重0.09//0.06
//	.Ki = 0.0011,					//积分项权重0.001//0.0018
//	.Kd = 0.003,					//微分项权重0.01//0.9
//	.ErrorInt_Max = 22000,				//输出限幅的最大值
//	.ErrorInt_Min = -22000,				//输出限幅的最小值	
//	.OutMax = 15,				//输出限幅的最大值
//	.OutMin = -15,				//输出限幅的最小值
//};


PID_t speed_x = {	//内环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = 0.12,					//比例项权重0.075//0.12//0.15
	.Ki = 0.002,					//积分项权重0.0012//0.002//0.002
	.Kd = 0.2,					//微分项权重0.0015//0.0015//0.002
	.ErrorInt_Max = 1500,				//输出限幅的最大值
	.ErrorInt_Min = -1500,				//输出限幅的最小值	
	.OutMax = 50,				//输出限幅的最大值
	.OutMin = -50,				//输出限幅的最小值
};

PID_t speed_y = {					//静止
	.Kp = 0.16,					//比例项权重0.09//0.06
	.Ki = 0.0011,					//积分项权重0.001//0.0018
	.Kd = 0.05,					//微分项权重0.01//0.9
	.ErrorInt_Max = 22000,				//输出限幅的最大值
	.ErrorInt_Min = -22000,				//输出限幅的最小值	
	.OutMax = 15,				//输出限幅的最大值
	.OutMin = -15,				//输出限幅的最小值
};

PID_t speed_jbx = {					//内环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = 0.25*0.6,					//比例项权重
	.Ki = 0,					//积分项权重
	.Kd = 0.2,					//微分项权重
	.ErrorInt_Max = 22000,				//输出限幅的最大值
	.ErrorInt_Min = -22000,				//输出限幅的最小值	
	.OutMax = 25,				//输出限幅的最大值
	.OutMin = -25,				//输出限幅的最小值
};

int key_1,key_2,key_3;
int acccx=0;
int acccy=0;
void motor_speed(int motor1,int motor2)
{
		if(motor1>0){Emm_V5_Vel_Control(4,0,motor1,acccx,1);delay_ms(2);}else{Emm_V5_Vel_Control(4,1,-motor1,acccx,1);delay_ms(2);}
		if(motor2>0){Emm_V5_Vel_Control(3,1,motor2,acccy,1);delay_ms(2);}else{Emm_V5_Vel_Control(3,0,-motor2,acccy,1);delay_ms(2);}
		Emm_V5_Synchronous_motion(0);
		delay_ms(2);
}

int duizhun=0;
#define ANGLE_FILTER_ALPHA  0.3f   // 角度补偿滤波系数 (0~1)，值越小越平滑但响应稍慢
#define ANGLE_MAX_OUT       15.0f  // 角度补偿最大输出限幅
#define ANGLE_MIN_OUT      -15.0f  // 角度补偿最小输出限幅
static float turn_smooth = 0.0f;

void Task8_Run(void)
{

							Laser_On();
				
							if(iflag==0)
							{
						
									PID_ErrorInt_Clear(&speed_x);
									PID_ErrorInt_Clear(&speed_y);
								PID_ErrorInt_Clear(&speed_jbx);
									iflag=1;
							}
							if(iflag==1)
							{

							speed_y.Actual=cy;
							speed_y.Target=taget_y;			
							PID_Update(&speed_y);
							speed_x.Actual=cx;
							speed_x.Target=taget_x;			
							PID_Update(&speed_x);
						turn=Angle_To_Angle(6.0f,0,0.55);
								
							turn_smooth = ANGLE_FILTER_ALPHA * turn + (1.0f - ANGLE_FILTER_ALPHA) * turn_smooth;

							// 限幅
							if(turn_smooth > ANGLE_MAX_OUT) turn_smooth = ANGLE_MAX_OUT;
							if(turn_smooth < ANGLE_MIN_OUT) turn_smooth = ANGLE_MIN_OUT;
						motor_speed((int)speed_x.Out-(int)turn_smooth,(int)speed_y.Out);	




							}
				


}
