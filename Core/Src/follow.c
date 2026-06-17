#include "follow.h"
#include "pid.h"
#include "map.h"

#define delay1 30//30
#define delay2 100//250


/*以下变量为控制运动变量*/

int Intersection=0;//0说明不做路口操作，1说明做路口操作
int cornertype=100;//路口类型
//int followturning;
int test1,test2;
int numreturn=0;
extern int current_status;//红外整体状态
extern int INFRARED_L2,INFRARED_L1,INFRARED_M,INFRARED_R1,INFRARED_R2;//红外单个状态

//返回值(flag_zhuanxiang=)0,1,2,3,77   0代表左转，1代表右转，2代表直行，3代表掉头,77代表错误
void task1(void)//循迹到终点去
{
    if(Intersection==0){//turn_OK取1说明转弯完成
        //转弯转完才进入
		CornerLinearmove();//这个函数最后会把turn_OK置为0
    }
    if(Intersection==1&&turn_OK==0){//
		line_distance=0;//直线距离清零
        if(cornertype==6){
            CarStop();//EndPointReach();
        }else{
//			MOTORTYPE=STOP;
////			stopnow(-1500);			
//			HAL_Delay(1000);
			//进入下列函数会使Intersection=0
            switch (followturning) {//followturning
            case 0:CornerLeftmove();break;//路口左转
            case 1:CornerRightmove();break;//路口右转
            case 2:CornerStraightMove();break;//路口直行
            case 3:CornerUturnMove();break;//路口调头
            default:break;  
            }
        }
		//time_dis=0;
    }
}

//gogo_relative[i] 0: 直行; 1 : 右转; 2 : 掉头; 3 : 左转; 7 : 结束标记（相对方向）
void task2(void)//从终点返回
{
    if(Intersection==0){
        CornerLinearmovereturn();
    }
    if(Intersection==1){
        switch (gogo_relative[numreturn]) {
        case 0:CornerStraightMove();numreturn++;break;
        case 1:CornerRightmove();numreturn++;break;
        case 2:CornerUturnMove();numreturn++;break;
        case 3:CornerLeftmove();numreturn++;break;
        case 7:EndPointReach();break;
        default:break;  
        }
    }
}

void CornerLinearmove(void)//在直线上行走直至在拐角往前走一段，进入这个函数的前提是intersection=0,进入路口的时候intersection=1
{	
	turn_OK=0;
	current_status_update();//红外状态更新
	if(current_status==1110||current_status==1100||current_status==11000||current_status==1000||current_status==110||current_status==11){
		/*直线修正*/
		MOTORTYPE=GO;
	}else if((current_status==11100||current_status==11110)||(current_status==111||current_status==1111)||(current_status==11111)||(current_status==0)){//进入路口
		Intersection=1;
		MOTORTYPE=STOP;//GO2
		HAL_Delay(delay1);
//		while(1)
//		{
//			MOTORTYPE=STOP;
//		}
		current_status_update();
		test1=current_status;//just for test delay1
		buzzer_FLAG1=1;//buzzer_50ms
		if(INFRARED_L2==1&&INFRARED_R2==0)//路口左边有黑线
		{
			MOTORTYPE=STOP;//GO2
			HAL_Delay(delay2);
//			MOTORTYPE=STOP;
//			HAL_Delay(100000);
			current_status_update();
			test2=current_status;//just for test delay2
			buzzer_FLAG1=1;//buzzer_50ms
			if(INFRARED_M==0)//左转路口
			{
				cornertype=1;//左转路口
				//followturning=0;//测试用
			}
			else//左T路口
			{
				cornertype=2;//左T路口
				//followturning=0;//测试用
			}
		}
		else if(INFRARED_L2==0&&INFRARED_R2==1)//路口右边有黑线
		{
			MOTORTYPE=STOP;//GO2
			HAL_Delay(delay2);//865
			current_status_update();
			test2=current_status;//just for test delay2
			buzzer_FLAG1=1;//buzzer_50ms
			if(INFRARED_M==0)//右转路口
			{
				cornertype=3;//右转路口
				//followturning=1;//测试用
			}
			else//右T路口
			{
				cornertype=4;//右T路口
				//followturning=2;//测试用
			}
		}
		else if(INFRARED_L2==1&&INFRARED_R2==1)//路口两边都有黑线
		{
			MOTORTYPE=STOP;//GO2
			HAL_Delay(delay2);//865
			current_status_update();
			test2=current_status;//just for test delay2
			buzzer_FLAG1=1;//buzzer_50ms
			if(INFRARED_M==0)//正T路口
			{
				cornertype=5;//正T路口
				//followturning=0;//测试用
			}
			else if(current_status==11111)//终点
			{
				cornertype=6;//终点
				//MOTORTYPE=STOP;//测试用
			}
			else//十字路口
			{
				cornertype=8;//十字路口
				//followturning=0;//测试用
			}
		}
		else if(INFRARED_L2==0&&INFRARED_R2==0)//断口
        {
			MOTORTYPE=STOP;//GO2
            cornertype=7;//断口
			//followturning=3;//测试用
        }
		get_absolute_dir();//获得4个绝对方向是否可行
        updatevalue();//更新转向的方向以及结构体
	}
	else
	{
		current_status_update();
//		MOTORTYPE=STOP;
	}
}

void CornerLinearmovereturn(void)//在直线上行走直至在拐角往前走一段，进入这个函数的前提是intersection=0,进入路口的时候intersection=1
{	
	turn_OK=0;
	current_status_update();//红外状态更新
	if(current_status==1110||current_status==1100||current_status==11000||current_status==1000||current_status==110||current_status==11){
		/*直线修正*/
		MOTORTYPE=GO;
	}else if((current_status==11100||current_status==11110)||(current_status==111||current_status==1111)||(current_status==11111)||(current_status==0)){//进入路口
		Intersection=1;
		MOTORTYPE=STOP;//GO2
		HAL_Delay(delay1);
//		while(1)
//		{
//			MOTORTYPE=STOP;
//		}
		current_status_update();
		test1=current_status;//just for test delay1
		buzzer_FLAG1=1;//buzzer_50ms
		if(INFRARED_L2==1&&INFRARED_R2==0)//路口左边有黑线
		{
			MOTORTYPE=STOP;//GO2
			HAL_Delay(delay2);
//			MOTORTYPE=STOP;
//			HAL_Delay(100000);
			current_status_update();
			test2=current_status;//just for test delay2
			buzzer_FLAG1=1;//buzzer_50ms
			if(INFRARED_M==0)//左转路口
			{
				cornertype=1;//左转路口
				//followturning=0;//测试用
			}
			else//左T路口
			{
				cornertype=2;//左T路口
				//followturning=0;//测试用
			}
		}
		else if(INFRARED_L2==0&&INFRARED_R2==1)//路口右边有黑线
		{
			MOTORTYPE=STOP;//GO2
			HAL_Delay(delay2);//865
			current_status_update();
			test2=current_status;//just for test delay2
			buzzer_FLAG1=1;//buzzer_50ms
			if(INFRARED_M==0)//右转路口
			{
				cornertype=3;//右转路口
				//followturning=1;//测试用
			}
			else//右T路口
			{
				cornertype=4;//右T路口
				//followturning=2;//测试用
			}
		}
		else if(INFRARED_L2==1&&INFRARED_R2==1)//路口两边都有黑线
		{
			MOTORTYPE=STOP;//GO2
			HAL_Delay(delay2);//865
			current_status_update();
			test2=current_status;//just for test delay2
			buzzer_FLAG1=1;//buzzer_50ms
			if(INFRARED_M==0)//正T路口
			{
				cornertype=5;//正T路口
				//followturning=0;//测试用
			}
			else if(current_status==11111)//终点
			{
				cornertype=6;//终点
				//MOTORTYPE=STOP;//测试用
			}
			else//十字路口
			{
				cornertype=8;//十字路口
				//followturning=0;//测试用
			}
		}
		else if(INFRARED_L2==0&&INFRARED_R2==0)//断口
        {
			MOTORTYPE=STOP;//GO2
            cornertype=7;//断口
			//followturning=3;//测试用
        }
		//get_absolute_dir();//获得4个绝对方向是否可行
        //updatevalue();//更新转向的方向以及结构体
	}
	else
	{
		current_status_update();
//		MOTORTYPE=STOP;
	}
}


//只执行一次
void CornerLeftmove(void)//路口左转，出去的时候intersection=0
{
	MOTORTYPE=STOP;
	stopnow(-300);//-150 -600路口急停1000,负后正前
	HAL_Delay(1000);
	MOTORTYPE=LEFT;//左转90度
	direct--;
	current_status_update();
    while (1) 
    {
		if(turn_OK==1){
			break;
		}
    }     
   current_status_update();
   MOTORTYPE=GO;
   HAL_Delay(1500);//这一段是不计入路口判定的
   Intersection=0;
   MOTORTYPE=GO;
}

void CornerRightmove(void)//路口右转，出去的时候intersection=0
{
	//stopnow(-200);//路口急停-1000
	//MOTORTYPE=STOP;
	MOTORTYPE=STOP;
	stopnow(-150);//-150 -500 -150
	HAL_Delay(500);//1000
	MOTORTYPE=RIGHT;//右转90度
	direct++;
	current_status_update();
    while (1) 
    {
		if(turn_OK==1){
			break;
		}
    }     
	current_status_update();
    MOTORTYPE=GO;
    HAL_Delay(1500);//这一段是不计入路口判定的
//	while(1){
//		current_status_update();
//		if(current_status!=1110){
//			MOTORTYPE=GO;
//		}else{
//			HAL_Delay(1500);//正确的进入路口//这个延时非常重要
//			break;
//		}	
//	}
   Intersection=0;
   MOTORTYPE=GO;
}

void CornerStraightMove(void)//路口直行，出去的时候intersection=0
{
    Intersection=0;
}

void CornerUturnMove(void)//调头转弯，出去的时候intersection=0
{	
	//stopnow(-200);//路口急停-1000
	//MOTORTYPE=STOP;
	MOTORTYPE=STOP;
	stopnow(-500);//路口急停1000,负后正前
	HAL_Delay(2000);
	MOTORTYPE=Uturn;//左转180度
	direct+=2;
	current_status_update();
    while (1) 
    {
		if(turn_OK==1){
			break;
		}
    }     
//	while(1){
//		current_status_update();
//		if(current_status!=1110){
//			MOTORTYPE=GO;
//		}else{
//			HAL_Delay(1500);//正确的进入路口//这个延时非常重要
//			break;
//		}	
//	}
   current_status_update();
   MOTORTYPE=GO;
   HAL_Delay(1500);//这一段是不计入路口判定的
   Intersection=0;
   MOTORTYPE=GO;
}

void EndPointReach(void)//到达终点//用于排查//死循环卡死（到达起点）
{
	stopnow(-500);//路口急停1000,负后正前
	while(1)
	{
	    CarStop();
	}
}

void EndPointReach2(void)//到达起点//用于排查
{
	stopnow(-500);//路口急停1000,负后正前
    while(1){
        CarStop();
    }
}


