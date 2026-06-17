#ifndef __PID_H__
#define __PID_H__

#include "stm32f1xx_hal.h"

enum MOTOR {
	GO=1,
	LEFT,
	RIGHT,
	STOP,
	GO2,
	Uturn
};
extern int MOTO1,MOTO2;
extern enum MOTOR MOTORTYPE;
extern int current_status;
extern int Target_Speed;
extern int Vertical_out,Velocity_out,Turn_out;
int balance(float Angle,float Gyro);
int velocity(int encoder_left,int encoder_right);
extern float Movement;//速度
void Control(void); //每隔10ms调用一次
void CarGo(void);
void CarGo2(void);
extern int line_distance;
//void CarLeft(void);
extern int buzzer_FLAG1,buzzer_FLAG2;
float angleDiff(float a, float b);//-180,180归一化函数
void turn_Left(void);//左转90度****
void turn_Right(void);//右转90度****
void turn_U(void);//左转180度****
//void CarRight(void);
void CarStop(void);
void current_status_update(void);
void stopnow(int itgr);//急停
void ChangeTurnAgle(float degree);//转向控制 degree>0右转 <0左转
void Turninit(float vel);//初始设置
int turnccd(int CCD,float gyro);//转向控制
int TurnAgle(void);
int Vertical(float Med,float Angle,float gyro_Y);
int Velocity(int Target,int encoder_L,int encoder_R);
int Turn(float gyro_Z,int Target_turn);
extern float Mid_Angle;
extern int Encoder_S;
extern int turn_OK;
#endif
