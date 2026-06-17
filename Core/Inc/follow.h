#ifndef __FOLLOW_H__
#define __FOLLOW_H__

#include "stm32f1xx_hal.h"
extern int Intersection;
extern int cornertype;//路口类型
extern int numreturn;
//extern int followturning;
void task1(void);//到终点去
void task2(void);//从终点返回
void CornerLinearmove(void);
void CornerLeftmove(void);
void CornerRightmove(void);
void CornerStraightMove(void);
void CornerUturnMove(void);
void EndPointReach(void);
void EndPointReach2(void);//到达起点//用于排查
void CornerLinearmovereturn(void);
#endif
