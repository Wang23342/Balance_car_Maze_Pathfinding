#ifndef __MAP_H__
#define __MAP_H__

#include "stm32f1xx_hal.h"
#include "map.h"
#include "encoder.h"
#include "follow.h"
#include "pid.h"

struct map													//地图结构体
{
	int x;														//x坐标
	int y;														//y坐标
	uint8_t qian;											//前方是否有路
	uint8_t hou;											//后方是否有路
	uint8_t left;											//左方是否有路
	uint8_t right;										//右方是否有路 
	uint8_t qian_view;
	uint8_t hou_view;
	uint8_t left_view;
	uint8_t right_view;
	uint8_t node_num;//可以不用									//岔路数量
	uint8_t no;												//编号
	struct map *next_qian;						//下一个前方的点
	struct map *next_hou;							//下一个后方的点
	struct map *next_left;						//下一个左方的点
	struct map *next_right;						//下一个右方的点
	struct map *next;									//下一个点
};


extern int p_tt; 														//当前点的编号
extern int g_tt;                                                      //g_tt为路径的长度 ,用于路径回溯
extern int n_tt;                                               //专用于回溯点编号的循环变量
extern int nomin;                                              //最小编号
extern int X;//存放绝对坐标
extern int Y;//存放绝对坐标
extern int direction_tt;										//存放上一次移动的方向，1向左，2向前，3向右，0向后（绝对方向）
extern int distance_tt;										//存放上一次移动的距离
extern int new_point, all_point, p_point; 	//新点，所有点数量，用于循环判断是否存在时的当前点（即一个局部使用的循环变量）
extern int get_qian,get_hou,get_left,get_right;
extern int followturning;
extern int deleteduandian;
extern struct map point[100]; 							//存放地图节点的数组
extern struct map save;       							//存放当前点的信息
extern struct map *go; //下一个点，当前点，上一个点
extern struct map *now;
extern struct map *last;
extern struct map *hp;//当前尾节点，上一个尾节点
extern struct map *tail; 
extern int gogo[100];
extern int gogo_relative[50];
extern int beginsignal;
extern volatile int time_dis; 
extern volatile int time_disA; 
extern volatile int flag; 


extern int direct;
extern int count;

//extern int *direction_pin;
extern int *distance_pin;
//extern int *location1_pin;
//extern int *location2_pin;

//extern int direction[50];
extern int distance[50];
//extern int location1[50];
//extern int location2[50];
extern int tempdirect;
//void directiondistanceupdate(void);

//void directionupdate(void);
void distanceupdate(void);


void updatevalue(void);
void TIMER_dis_INST_IRQHandler(void);
void start_point(void);
int add_point(void);
int max_node_view(void);//寻找当前节点访问值的最大值
int get_min_node_view(void);//返回非零的最小节点
void calc_node_num(void);//计算有几个分叉点
void get_absolute_dir(void);//这个函数用于获得get_qian,get_hou,get_left,get_right，判断路口4个方向是否有路
void gogocalculate(void);//计算返回的gogo数组
void get_return_dir(void);//通过gogo计算出相对的转向


#endif
