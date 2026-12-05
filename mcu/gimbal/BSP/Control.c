#include "control.h"
#include "stm32f4xx.h"                  // Device header
#include "soft_i2c.h"
#include "gray_detection.h"
#include "nchd12.h"
#include "delay.h"




int16_t Track_Control(float Track_p, float Track_i, float Track_d)
{
    float p, i, d, Track;
     static float	error,integral,last_error;
    error = -gray_status[0];
    
    // PID??
    p = Track_p * error;
    
    integral += error;
//    if(integral > MAX_INTEGRAL) integral = MAX_INTEGRAL;
//    if(integral < -MAX_INTEGRAL) integral = -MAX_INTEGRAL;
    i = Track_i * integral;
    
    d = Track_d * (error - last_error);
    
    Track = p + i + d;
    

//    if(turn > MAX_TURN) turn = MAX_TURN;
//    if(turn < -MAX_TURN) turn = -MAX_TURN;
   
    last_error = error;
		 
		return  Track;
}

void PID_Update(PID_t *p)
{
	//上一次误差赋值
	p->Error1 = p->Error0;					
	//偏差计算
	p->Error0 = p->Target - p->Actual;		
	//积分
	p->ErrorInt += p->Error0;	
	//积分限幅
	if (p->ErrorInt > p-> ErrorInt_Max) {p->ErrorInt = p->ErrorInt_Max;}	
	if (p->ErrorInt < p->ErrorInt_Min) {p->ErrorInt = p->ErrorInt_Min;}	
	//输出计算
	p->Out = p->Kp * p->Error0 + p->Ki * p->ErrorInt + p->Kd * (p->Error0 - p->Error1);
	//输出限幅
	if (p->Out > p->OutMax) {p->Out = p->OutMax;}	
	if (p->Out < p->OutMin) {p->Out = p->OutMin;}	
}
void PID_ErrorInt_Clear(PID_t *p)
{
	p->ErrorInt = 0;
}

