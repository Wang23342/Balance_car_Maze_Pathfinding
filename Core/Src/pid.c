#include "pid.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "mpu6050.h"
#include "motor.h"
#include "filter.h"
#include "math.h"
#include "encoder.h"
#include "follow.h"
#include "gpio.h"
#define PI 3.1415926
#define SPEED_Y 20//俯仰角最大设定速度（前后）17
#define SPEED_Z 1500//偏航角最大设定速度（左右）1500


//extern int b;
//传感器数据变量
extern int Speed_Left,Speed_Right;//左右实际速度
extern float angle;//卡尔曼滤波后的修正角
float pitch,roll,yaw;//角
short gyrox,gyroy,gyroz;//角速度
short aacx,aacy,aacz;//角加速度
extern int INFRARED_L2,INFRARED_L1,INFRARED_M,INFRARED_R1,INFRARED_R2;//红外
int current_status;
int Encoder_S;
int turni=0,turnj=0,turnislow,turnjslow;							//快慢转累计控制变量
int Tmax,rmis,lmis;																		//快转上限与偏移
int Tmaxslow,rmisslow,lmisslow;												//慢转上限与偏移
int Flag_buf_yaw;//yaw进入buf的标志
float i=0,buf_yaw=0;
enum MOTOR MOTORTYPE;
int turn_OK=0;//取1说明转弯完成
int PWM_out;//串级PID使用
//float Accel_Angle;
int buzzer_FLAG1=0,buzzer_FLAG2=0;

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern uint8_t Fore,Back,Left,Right;
//闭环控制中间变量
int Vertical_out,Velocity_out,Turn_out,Target_Speed,Target_turn,MOTO1,MOTO2,Balance_Pwm,Velocity_Pwm;
float Mid_Angle=-2;//-2.3
float Vertical_Kp=980,Vertical_Kd=2.4;//串级
float Velocity_Kp=-0.18,Velocity_Ki=-0.0009 ;//速度环PI控制器
float Turn_Kp=1,Turn_Kd=0;//转向环PD控制器
/*pid2使用参数*/
float Movement;//速度
float Encoder_Integral;//速度积分
int line_distance=0;

uint8_t stop;

/*下为控制函数*/


void Control(void) //每隔10ms调用一次
{
	float Accel_Angle;
	//1、读取编码器和陀螺仪的数据(Speed_Left,Speed_Right是在tim.c中得到的)
	Speed_Left=-Read_Speed(&htim2);
	Speed_Right=Read_Speed(&htim3);
	line_distance=Speed_Left+Speed_Right+line_distance;//左右轮的距离之和
	mpu_dmp_get_data(&pitch,&roll,&yaw);
	MPU_Get_Gyroscope(&gyrox,&gyroy,&gyroz);
	MPU_Get_Accelerometer(&aacx,&aacy,&aacz);
	//1.1、卡尔曼滤波计算：输入角度  	
	Accel_Angle=-atan2(aacx,aacz)*180/PI;                 
	Kalman_Filter(Accel_Angle,gyroy/16.4);
	
	current_status_update();//获取红外值
	switch(MOTORTYPE){
		case GO:
			CarGo();
		break;
		case LEFT:
			turn_Left();
		break;
		case RIGHT:
		    turn_Right();
		break;
		case STOP:
			CarStop();
		break;
		case GO2:
			CarGo2();
		break;
		case Uturn:
			turn_U();
		break;
	}
	
//	//1.2、遥控
//	//if((Fore==0)&&(Back==0))Target_Speed=0;//未接收到前进后退指令——>速度清零，保持原地平衡
//	/*前后*/
//	if(Fore==1)//前进
//	{
//		CarGo();
//		Mid_Angle=-5;//测试前进的机械中值
//		//Target_Speed--;//正负和极性有关，速度递增或递减
//	}
//	if(Back==1)//后退(调头)
//	{
//		turn_U();
//		Mid_Angle=-2;
//		//Target_Speed++;
//	}
//	//Target_Speed=Target_Speed>SPEED_Y?SPEED_Y:(Target_Speed<-SPEED_Y?(-SPEED_Y):Target_Speed);//前后速度限幅
//	
//	/*左右*/
//	//if((Left==0)&&(Right==0)&&(Back==0))Target_turn=0;//未接收到左右指令——>转向速度为零
//	if(Left==1)
//	{
//		Mid_Angle=-2;
//		turn_Left();
//	}//Target_turn+=300;//左转
//	if(Right==1)
//	{
//		Mid_Angle=-2;
//		turn_Right();
//	}//Target_turn-=300;//右转
//	//Target_turn=Target_turn>SPEED_Z?SPEED_Z:(Target_turn<-SPEED_Z?(-SPEED_Z):Target_turn);//左右速度限幅
//	if(Fore==0)Target_Speed=0;
	/*转向约束*/
	//可以认为，这是在不做红外的时候通过MPU6050做的左右平衡
	//if((Left==0)&&(Right==0))Turn_Kd=0;//0.6;//未接收到左右指令——>开启转向约束
	//else if((Left==1)||(Right==1))Turn_Kd=0;//接收到左右指令——>去掉转向约束
	
/*遥控测试转弯固定角度*/
//	if(Back==1)turn_U();
//	if(Left==1)turn_Left();
//	if(Right==1)turn_Right();
	
	
	//1.2、速度和转向约束
	//Target_Speed=Target_Speed>SPEED_Y?SPEED_Y:(Target_Speed<-SPEED_Y?(-SPEED_Y):Target_Speed);//前后速度限幅
	Target_turn=Target_turn>SPEED_Z?SPEED_Z:(Target_turn<-SPEED_Z?(-SPEED_Z):Target_turn);//左右速度限幅
	
	
	//2、将数据传入PID控制器，计算输出结果，即左右电机转速值
	
	/*参考草履虫的串级速度环和直立环*/
//	Velocity_out=Velocity(Target_Speed,Speed_Left,Speed_Right);速度环
//	Vertical_out=Vertical(Velocity_out+Mid_Angle,angle,gyroy);直立环(Velocity_out+Mid_Angle,pitch,gyroy)
//	PWM_out=Vertical_out;
	Turn_out=Turn(gyroz,Target_turn);//转向环
	Balance_Pwm=balance(angle,gyroy);                     //===平衡PID控制	
	Velocity_Pwm=velocity(Speed_Left,Speed_Right);                    //===速度环PID控制	 
//	if(MOTORTYPE==LEFT){
//		MOTO1=PWM_out-Turn_out;
//		MOTO2=PWM_out+Turn_out+1000;
//	}else if(MOTORTYPE==RIGHT){
//		MOTO1=PWM_out-Turn_out+1000; 
//		MOTO2=PWM_out+Turn_out;
//	}else if(MOTORTYPE==Uturn){
//		MOTO1=PWM_out-Turn_out-1000; 
//		MOTO2=PWM_out+Turn_out+2000;
//	}else{
//		MOTO1=PWM_out-Turn_out; 
//		MOTO2=PWM_out+Turn_out;
//	}
	if(MOTORTYPE==LEFT){
		MOTO1=Balance_Pwm+Velocity_Pwm-Turn_out;
		MOTO2=Balance_Pwm+Velocity_Pwm+Turn_out+1000;
	}else if(MOTORTYPE==RIGHT){
		MOTO1=Balance_Pwm+Velocity_Pwm-Turn_out+1000;
		MOTO2=Balance_Pwm+Velocity_Pwm+Turn_out;
	}else if(MOTORTYPE==Uturn){
		MOTO1=Balance_Pwm+Velocity_Pwm-Turn_out-1000;
		MOTO2=Balance_Pwm+Velocity_Pwm+Turn_out+2000;
	}else{
		MOTO1=Balance_Pwm+Velocity_Pwm-Turn_out;
		MOTO2=Balance_Pwm+Velocity_Pwm+Turn_out;
	}
	Limit(&MOTO1,&MOTO2);
	Load(MOTO1,MOTO2);
	
	
	/*buzzer_50ms*/
	if(buzzer_FLAG1==1)
	{
		HAL_GPIO_WritePin(GPIOA,BUZZER_Pin,GPIO_PIN_SET);
		buzzer_FLAG2++;
		if(buzzer_FLAG2==5){
			buzzer_FLAG1=0;
			buzzer_FLAG2=0;
			HAL_GPIO_WritePin(GPIOA,BUZZER_Pin,GPIO_PIN_RESET);
		}
	}
}
//float Balance_Kp=650,Balance_Kd=1.8,Velocity_Kp=380,Velocity_Ki=1.9;//PID参数
/*pid修改版直立环*/
int balance(float Angle,float Gyro)
{  /*3.2-3.5*/
   float Bias,kp=705,kd=3;//kp=705,kd=2.22(正极性)kp=705,kd=3;
	 int balance;
	 Bias=Angle-Mid_Angle;       //===求出平衡的角度中值 
	 balance=kp*Bias+Gyro*kd;   //===计算平衡控制的电机PWM  PD控制 
	 return balance;
}

/*pid修改版速度环*/
int velocity(int encoder_left,int encoder_right)
{    
	//150
     float kp=150,ki=0.5;//kp=80,ki=0.4(正极性)
//    ki=kp/200; 
	static float Velocity,Encoder_Least,Encoder;
  // 	Movement=-30;   //速度设定
	// Movement=0;//速度设定
//    if (turnmode==0)
//    {
// 
//	       //   &&Distance>200        
//		if(1==Flag_Qian&&Distance>400)    	Movement=-60/Flag_sudu;	         //===前进标志位置1 
//		else if(1==Flag_Hou)	Movement=60/Flag_sudu;         //===后退标志位置1
//	  else  Movement=0;	
//    }
    //寻线速度
//    else if(xunxiango!=0&&Distance>400) Movement=-25*xunxiango;
//    else Movement=0;
   //=============速度PI控制器=======================//	
		Encoder_Least =(encoder_left+encoder_right)-0;                     
		Encoder *= 0.8;		                                               
		Encoder += Encoder_Least*0.2;	                                  
		Encoder_Integral +=Encoder;                                      
		Encoder_Integral=Encoder_Integral-Movement;                     
		if(Encoder_Integral>11000)  	Encoder_Integral=11000;         
		if(Encoder_Integral<-11000)	Encoder_Integral=-11000;            
		Velocity=Encoder*kp+Encoder_Integral*ki;                       
//		if(Turn_Off(Angle_Balance,Voltage)==1||Flag_Stop==1)   Encoder_Integral=0;    
	  return Velocity;
}




//直立环PD控制器
//输入：期望角度、真实角度、角速度

int Vertical(float Med,float Angle,float gyro_Y)
{
	int temp;
	temp=Vertical_Kp*(Angle-Med)+Vertical_Kd*gyro_Y;
	return temp;
}



//速度环PI控制器
//输入：期望速度、左编码器（真实速度）、右编码器（真实速度）
//	Velocity_out=Velocity(Target_Speed,Speed_Left,Speed_Right);
int Velocity(int Target,int encoder_L,int encoder_R)
{
	static int Err_LowOut_last;
	static float a=0.8;
	int Err,Err_LowOut,temp;
	Velocity_Ki=Velocity_Kp/200;
	//1、计算偏差值
	//Err=(encoder_L+encoder_R)-Target;
	Err=(encoder_L+encoder_R)-Target;
	//2、低通滤波
	Err_LowOut=(1-a)*Err+a*Err_LowOut_last;
	Err_LowOut_last=Err_LowOut;
	//3、积分
	Encoder_S+=Err_LowOut;
	
	//Encoder_S=Encoder_S-Target;
	//4、积分限幅(-20000~20000)3555555
	Encoder_S=Encoder_S>20000?20000:(Encoder_S<(-20000)?(-20000):Encoder_S);
	if(stop==1)Encoder_S=0,stop=0;//蓝牙遥控使用stop
	//5、速度环计算
	temp=Velocity_Kp*Err_LowOut+Velocity_Ki*Encoder_S;
	return temp;
}

//转向环PD控制器
//输入：角速度、角度值
int Turn(float gyro_Z,int Target_turn)
{
	int temp;
	temp=Turn_Kp*Target_turn+Turn_Kd*gyro_Z;//Kp越大，转向越快；Kd越大，直线越稳
	return temp;
}

/*运动函数*/
/*直线运动及直线修正*/
/*含有直线修正的直线行驶*/
void CarGo(void)
{
	Movement=-50;
	Mid_Angle=-3;
	Target_turn=0;
	if(INFRARED_R2)Target_turn-=1000;
	if(INFRARED_R1)Target_turn-=300;//80
	if(INFRARED_M)Target_turn+=0;
	if(INFRARED_L1)Target_turn+=300;//100
	if(INFRARED_L2)Target_turn+=1000;
}

/*不含有直线修正的直线行驶*/
void CarGo2(void)
{
	Movement=-50;
	Mid_Angle=-3;
	Target_turn=0;
}


///*左转*/
//void CarLeft(void)
//{
////	stopnow(-1000);
//	Target_turn+=80;
//	Target_Speed=Target_Speed>SPEED_Y?SPEED_Y:(Target_Speed<-SPEED_Y?(-SPEED_Y):Target_Speed);//前后速度限幅
//	Target_turn=Target_turn>SPEED_Z?SPEED_Z:(Target_turn<-SPEED_Z?(-SPEED_Z):Target_turn);//左右速度限幅
//}

float angleDiff(float a, float b) {
	float diff = a - b;
	// 将差值归一化到[-180, 180)
	while (diff > 180) diff -= 360;
	while (diff <= -180) diff += 360;
	return diff;
}

//左转90度
void turn_Left(void)
{
	//stopnow(-1500);
	Movement=0;
	if(Flag_buf_yaw==0)
	{
		buf_yaw=yaw;//存一个现态
		Target_turn+=35;//左转
		Flag_buf_yaw=1;//设置标志位
	}
	else
	{
		i=fabs(angleDiff(yaw,buf_yaw));//i=fabs(yaw-buf_yaw);
		if(i>=85&&i<=95)//转弯完成
		{
				Left=0;//蓝牙测试
				Target_turn=0;
				buf_yaw=0;
				i=0;
				Flag_buf_yaw=0;
				turn_OK=1;
		}
		else
		{
			Target_turn+=35;//左转35
		}
	}
}

//右转90度
void turn_Right(void)
{
	//stopnow(-1500);
	Movement=0;
	if(Flag_buf_yaw==0)
	{
		buf_yaw=yaw;//存一个现态
		Target_turn-=35;//右转
		Flag_buf_yaw=1;//设置标志位
	}
	else
	{
		i=fabs(angleDiff(yaw,buf_yaw));//i=fabs(yaw-buf_yaw);
		if(i>=85&&i<=95)//转弯完成
		{
				Right=0;
				Target_turn=0;
				buf_yaw=0;
				i=0;
				Flag_buf_yaw=0;
				turn_OK=1;
		}
		else
		{
			Target_turn-=35;//右转35
		}
	}
}

//左转180度
void turn_U(void)
{
//stopnow(-1500);
	Movement=0;
	if(Flag_buf_yaw==0)
	{
		buf_yaw=yaw;//存一个现态
		Target_turn+=35;//左转
		Flag_buf_yaw=1;//设置标志位
	}
	else
	{
		i=fabs(angleDiff(yaw,buf_yaw));//i=fabs(yaw-buf_yaw);
		if(i>=175&&i<=185)//转弯完成
		{
				Back=0;
				Target_turn=0;
				buf_yaw=0;
				i=0;
				Flag_buf_yaw=0;
				turn_OK=1;
		}
		else
		{
			Target_turn+=35;//左转35
		}
	}
}


///*右转*/
//void CarRight(void)
//{
////	stopnow(-1000);
//	Target_turn-=80;
//	Target_Speed=Target_Speed>SPEED_Y?SPEED_Y:(Target_Speed<-SPEED_Y?(-SPEED_Y):Target_Speed);//前后速度限幅
//	Target_turn=Target_turn>SPEED_Z?SPEED_Z:(Target_turn<-SPEED_Z?(-SPEED_Z):Target_turn);//左右速度限幅
//}

/*停止*/
void CarStop(void)
{
	Movement=0;
	Mid_Angle=-2;
	Target_turn=0;
}


void current_status_update(void)//获取红外情况
{
    current_status=10000*INFRARED_L2+1000*INFRARED_L1+100*INFRARED_M+10*INFRARED_R1+1*INFRARED_R2;
}

/**************************************************************************
函数功能：全局变量速度急刹车
入口参数：无
返回  值：无
作    者：cyh
**************************************************************************/
void stopnow(int itgr){
	Movement=0;
	Encoder_Integral=itgr;
}
//风//格的
/**************************************************************************
函数功能：任意角转向转换 
入口参数：无
返回  值：转向控制PWM
作    者：cyh
**************************************************************************/
void ChangeTurnAgle(float degree){//转向控制 degree>0右转 <0左转
	    //***角度转换***//
	    if(degree>0&&degree<=100)
				turni=(int)(Tmax-degree/180*Tmax);
			else if(degree>100)
				turnislow=(int)(Tmaxslow-degree/180*Tmaxslow);
			else if(degree<0&&degree>=-100)
				turnj=(int)(Tmax+degree/180*Tmax);
			else 
				turnjslow=(int)(Tmaxslow+degree/180*Tmaxslow);

}


/**************************************************************************
函数功能：转向初始化
入口参数：无
返回  值：转向控制PWM
作    者：cyh
**************************************************************************/
void Turninit(float vel){//转向控制初始化
	     //***转换***//
	    Tmax=(int)(56*110/vel);                                       //实验得
	    //***角度转换***//
      rmis=64+vel;
	    lmis=64-vel;
	    turni=Tmax;
	    turnj=Tmax;
	    Tmaxslow=(int)(56*110*2/vel);
      rmisslow=64+(int)(vel/2);
	    lmisslow=64-(int)(vel/2);
	    turnislow=Tmaxslow;
	    turnjslow=Tmaxslow;

}

/**************************************************************************
函数功能：ccd转向控制  修改转向速度，请修改Turn_Amplitude即可
入口参数：ccd参数 转向陀螺仪
返回  值：转向控制PWM
作    者：平衡小车之家
**************************************************************************/
int turnccd(int CCD,float gyro){//转向控制
	float Turn;     
  float Bias,kp=42,Kd=-0.12;	//0.12  
	  Bias=CCD-64;
	 Turn=-Bias*kp-gyro*Kd;
	  return Turn;
}

/**************************************************************************
函数功能：任意角任意速度转向控制 
入口参数：无
返回  值：转向控制PWM
作    者：cyh
**************************************************************************/
int TurnAgle(void){//转向控制 degree>0右转 <0左转
	    int turn;
      //***具体判别***//	
	    if(turni<Tmax&&turnj==Tmax/*&&turnislow==Tmaxslow&&turnjslow==Tmaxslow*/)               //0  180 ,55 90
			turn=turnccd(rmis,yaw);                                //===ccd转向环PID控制 
	    else if(turni==Tmax&&turnj<Tmax/*&&turnislow==Tmaxslow&&turnjslow==Tmaxslow*/)	
			//turn=turnccd(lmis,Gyro_Turn);
		turn=turnccd(64,yaw);
			else if(turni==Tmax&&turnj==Tmax&&turnislow<Tmaxslow&&turnjslow==Tmaxslow)
				
			turn=turnccd(rmisslow,yaw);  
			else if(turni==Tmax&&turnj==Tmax&&turnislow==Tmaxslow&&turnjslow<Tmaxslow)
				
			turn=turnccd(lmisslow,yaw);                            //===ccd转向环PID控制 
			else if(turni==Tmax&&turnj==Tmax/*&&turnislow==Tmaxslow&&turnjslow==Tmaxslow*/)
			turn=turnccd(777,yaw);    //CCD_Zhongzhi                              //===不用ccd时调试用 			
			else //可能
			{
			Target_Speed=0;
			turn=turnccd(64,yaw);
			}
			if(turni!=Tmax) turni++;//!Flag_Stop&&
			if(turnj!=Tmax) turnj++;//!Flag_Stop&&
			if(turnislow!=Tmaxslow) turnislow++;//!Flag_Stop&&
			if(turnjslow!=Tmaxslow) turnjslow++;//!Flag_Stop&&
			return turn;
}

