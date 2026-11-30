#ifndef __PID_H__
#define __PID_H__
#include "main.h"
#include "my_motor.h"


extern float Fuzzy_P(float E,float EC);
extern float Fuzzy_D(float E,float EC);


typedef struct {
	float Kp;  // 比例系数
	float Ki;  // 积分系数
	float Kd;  // 微分系数

	float previousError;  // 上一次误差
	float I_Out;  // 积分项累加值
	float OutputMin;  // 输出下限
	float OutputMax;  // 输出上限
	
	float Output;  // 输出值
} Pid_TypeDef;

typedef struct {
	float Kp;  // 比例系数
	float Ki;  // 积分系数
	float Kd;  // 微分系数

	float Error;  // 本次误差
	float Error_Last;  // 上次误差
	float Error_Pre;  // 上上次误差

	float Out_Put_Min;  // 限幅
	float Out_Put_Max;
	
	float Output;
} Incremental_PID_TypeDef;

extern Pid_TypeDef x_pid;  // x
extern Pid_TypeDef y_pid;  // y

void ALL_PID_Init(void);
void PID_Reset(Pid_TypeDef *PID);
void PID_Init(Pid_TypeDef *PID, float Kp, float Ki, float Kd, float OutputMax, float OutputMin);
float Get_PID_Value(Pid_TypeDef *PID, float error);
void Incremental_PID_Init(Incremental_PID_TypeDef *PID, float Kp, float Ki, float Kd, float Out_Put_Max, float Out_Put_Min);
float Get_Incremental_PID_Value(Incremental_PID_TypeDef *PID, float Error);

void fuzzy_pid_x(void);

#endif

