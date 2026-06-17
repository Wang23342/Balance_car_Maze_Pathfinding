#include "map.h"
#include "encoder.h"
#include "follow.h"
#include "motor.h"
#include "map.h"
#include "pid.h"
#define deviation 2000//距离                                    //允许误差，单位0.5s
//int yp=0;//y+   前（2）
//int yn=1;//y-   后（4）
//int xp=2;//x+   右（3）
//int xn=3;//x-   左（1）



int tempdirect=0;
int followturning=77;
int p_tt=0; 														//当前点的编号
int direction_tt=2;										//存放上一次移动的方向，1向左，2向前，3向右，0向后（绝对方向）
int distance_tt=0;										//存放上一次移动的距离
int new_point, all_point, p_point; 	//新点，所有点数量，用于循环判断是否存在时的当前点（即一个局部使用的循环变量）
int get_qian=3;
int get_hou=3;
int get_left=3;
int get_right=3;
int deleteduandian=78;
int g_tt=0;
int n_tt=0;                                     //循环变量，最小点
int nomin=0;
struct map point[100]; 							//存放地图节点的数组
struct map save;       							//存放当前点的信息
struct map *go; //下一个点
struct map *now;//当前点
struct map *last;//上一个点
struct map *hp, *tail; //当前尾节点，上一个尾节点
int gogo[100];
int gogo_relative[50];
int beginsignal=1;
//以下为原有代码
volatile int time_dis = 0; 
volatile int time_disA = 0; 
volatile int flag = 0;

int X=0;//X,Y在路口更新，是坐标的全局变量
int Y=0;
int direct=2;//direct是绝对方向，是全局变量，是来的方向//初值是多少？  /////////////////

int count=0;

//int direction[50]={0};
int distance[50]={0};
//int location1[50]={0};
//int location2[50]={0};

//int *direction_pin=direction;
int *distance_pin=distance;
//int *location1_pin=location1;//横坐标
//int *location2_pin=location2;//纵坐标
//以下函数用于获得距离，绝对方向和点坐标
//////////////////////////
//上传方向数组且count+1

//y+   前（2）
//y-   后（0）
//x+   右（3）
//x-   左（1）


//上传位移数组
void distanceupdate (void)
{
	//distance_tt=time_dis;
	distance_tt=line_distance;
}

//上传值给point结构体
void updatevalue(void)
{
    distanceupdate();
    followturning=add_point();
}

void TIMER_dis_INST_IRQHandler(void)
{
    time_dis++;
}

void start_point(void)							//初始化第一个节点
{
	point[0].x = 0;
	point[0].y = 0;
	point[0].qian = 1;
	point[0].hou = 0;
	point[0].left = 0;
	point[0].right = 0;
	point[0].node_num = 1;  //可以不用
	point[0].qian_view = 0;
	point[0].hou_view = 0;
	point[0].left_view = 0;
	point[0].right_view = 0;
	point[0].no = 0;
	point[0].next_qian = &save;
	point[0].next_hou = &save;
	point[0].next_left = &save;
	point[0].next_right = &save;
	point[0].next = &save;
	save = point[0];
	save.qian = 0;
    save.node_num =0;//
	point[0].qian_view = 1;
    all_point=1;
    direct=42;
	direction_tt = 42;						//方向为2，向前，开始的绝对方向为向前
	p_tt = 0;										//当前点的编号为0
	for(int temp_i_t=1;temp_i_t<100;temp_i_t++)
    {
        point[temp_i_t]=save;
    }
    last = &point[0];     		//上一个点为第一个点 ，因为第一个节点没有上一个点
	go = last->next_qian;			//当前点为上一个点的前方下一个点 ,此时有go==save
    X=0;
    Y=0;
    deleteduandian=90;//用于删除断点
    for(int i_t=0 ; i_t < 100; i_t++){
		gogo[i_t] = 7;          //7代表结束
        gogo_relative[i_t] =7;
	}
    beginsignal=1;
}

//返回值(flag_zhuanxiang=)0,1,2,3,77   0代表左转，1代表右转，2代表直行，3代表掉头,77代表错误
int add_point(void)
{
    direction_tt=direct%4;
    int flag_zhuanxiang=77;//错误标记(局部变量)
    //int deleteduandian=77;//用于删除断点
    //计算坐标X,Y
    X=last->x;
    Y=last->y;
    switch (direction_tt) {
        case 0:Y=Y-distance_tt; break;
        case 1:X=X-distance_tt; break;
        case 2:Y=Y+distance_tt; break;
        case 3:X=X+distance_tt; break;
    }
    int p_point=0;//p_point是一个局部变量
    /////////////////////////////////////////////////////
    while(p_point<all_point-1){
        if((X>(point[p_point].x-deviation))&&(X<(point[p_point].x+deviation))){
            if((Y>(point[p_point].y-deviation))&&(Y<(point[p_point].y+deviation))){
                //if(p_tt>=point[p_point].no-1){
                //}
                //这里是遇到重复点的情况
                
                //p_t为当前点的编号 大于p_point，遍历完所有点


                    now = &point[p_point];//当前点更新为找到的点
                    ///////////////////////重复点时
                    //对重复点坐标的操作
                    /*switch (direction_tt) {
                        case 0:Y=Y-distance_tt; break;
                        case 1:X=X-distance_tt; break;
                        case 2:Y=Y+distance_tt; break;
                        case 3:X=X+distance_tt; break;
                    }
                    now->x=X;
                    now->y=Y;*/
                    ///////////////////////
                    //go=last;
                    //下面这个switch是用来记录view和记录点和点之间的连接关系,这里赋值的是第一个进入的view
                    switch (direction_tt%4) {
                        case 1:
                            last->next_left=now;
                            now->next_right=last;
                            now->right_view = max_node_view();
                        break;
                        case 2:
                            last->next_qian=now;
                            now->next_hou=last;
                            now->hou_view = max_node_view();
                        break;
                        case 3:
                            last->next_right=now;
                            now->next_left=last;
                            now->left_view = max_node_view();
                        break;
                        case 0:
                            last->next_hou=now;
                            now->next_qian=last;
                            now->qian_view = max_node_view();
                        break;
                    }
                    //
                    //返回值flag_zhuanxiang=0,1,2,3,77   0代表左转，1代表右转，2代表直行，3代表掉头,77代表错误
                    //
                    //下面这个switch是用来完成go指针的指向,同时再做一次view的赋值操作，这里赋值的是出路口的第二个view，同时返回一个相对的转向方向
                    int temp_flag= get_min_node_view();//temp_flag指的是now的4个方向的view的最小的一个方向
                    switch (temp_flag) {
                        case 0:
                            go=now->next_hou;
                            now->hou_view=max_node_view();
                            if(direction_tt%4==0)flag_zhuanxiang=2;
                            if(direction_tt%4==1)flag_zhuanxiang=0;
                            if(direction_tt%4==2)flag_zhuanxiang=3;
                            if(direction_tt%4==3)flag_zhuanxiang=1;
                        break;
                        case 1:
                            go=now->next_left;
                            now->left_view=max_node_view();
                            if(direction_tt%4==0)flag_zhuanxiang=1;
                            if(direction_tt%4==1)flag_zhuanxiang=2;
                            if(direction_tt%4==2)flag_zhuanxiang=0;
                            if(direction_tt%4==3)flag_zhuanxiang=3;
                        break;
                        case 2:
                            go=now->next_qian;
                            now->qian_view=max_node_view();
                            if(direction_tt%4==0)flag_zhuanxiang=3;
                            if(direction_tt%4==1)flag_zhuanxiang=1;
                            if(direction_tt%4==2)flag_zhuanxiang=2;
                            if(direction_tt%4==3)flag_zhuanxiang=0;
                        break;
                        //返回值flag_zhuanxiang=0,1,2,3,77   0代表左转，1代表右转，2代表直行，3代表掉头,77代表错误
                        case 3:
                            go=now->next_right;
                            now->right_view=max_node_view();
                            if(direction_tt%4==0)flag_zhuanxiang=0;
                            if(direction_tt%4==1)flag_zhuanxiang=3;
                            if(direction_tt%4==2)flag_zhuanxiang=1;
                            if(direction_tt%4==3)flag_zhuanxiang=2;
                        break;
                    }
                    //p_tt++;
                    last = now;
                    //返回一个转弯的方向

                    //////////***********************************/////////这是对删除断点的处理，重复点
                    //4.20修改了view的正负值以及max_node_view()的赋值逻辑
                    if(deleteduandian==1){//如果上一次做了一个删除的判断
                        switch (direction_tt%4) {
                            case 0:{//当前方向向后
                                now->qian=0;
                                now->qian_view=99;//这里修改为一个负数
                                now->node_num=now->node_num-1;
                            break;}
                            case 1:{//当前方向向左
                                now->right=0;
                                now->right_view=99;
                                now->node_num=now->node_num-1;
                            break;}
                            case 2:{//当前方向向前
                                now->hou=0;
                                now->hou_view=99;
                                now->node_num=now->node_num-1;
                            break;}
                            case 3:{//当前方向向右
                                now->left=0;
                                now->left_view=99;
                                now->node_num=now->node_num-1;
                            break;}
                        }
                        deleteduandian=0;
                    }
                    if(now->node_num==1)
                    {
                        if(p_point!=0){//这里要防止第一个路口的编号变成99（node_num==1时候）
                            deleteduandian=1;
                            now->no=99;//将编号变大，降低回来识别的优先级
                        }
                    }
                    //////////***********************************/////////
                    calc_node_num();//
                    return flag_zhuanxiang; 
            }
        }
        
        //if(p_tt>=point[p_point].no-1){}
        p_point++;
    }
    
    //以下是新点的情况
    flag_zhuanxiang=77;//错误标记(局部变量)
    new_point = all_point;						//上面的判断是否以及存在不成立，即不存在，可以添加该节点，该节点号为当前数量（因为节点0的时候总数为1，即ALL=new+1）
    all_point++;											//所有节点的数量加1
    now = &point[new_point];					//map类型的now指针指向当前节点
    ///////////////////////新点时
    //对新点坐标的处理
    switch (direction_tt%4) {
        case 0:{
            now->x=last->x;
            now->y=last->y-distance_tt;
        break;}
        case 1:{
            now->y=last->y;
            now->x=last->x-distance_tt;
        break;}
        case 2:{
            now->x=last->x;
            now->y=last->y+distance_tt;
        break;}
        case 3:{
            now->y=last->y;
            now->x=last->x+distance_tt;
        break;}
    }
    //now->x = X;										//记录当前节点的x坐标
    //now->y = Y;										//记录当前节点的y坐标
    ///////////////////////
    now->qian = get_qian;							//记录当前节点是否可以向前走
    now->hou = get_hou;								//记录当前节点是否可以向后走
    now->left = get_left;							
    now->right = get_right;
    
    //对起点(point[1])的特殊化处理
    if(new_point==1){
        now->hou=0;
    }

	calc_node_num();
    p_tt++;														//当前节点编号加1
    now->no = p_tt;										//当前节点的编号为当前编号
    ///////////*********///////////这里是对新点的断路处理，让编号变大，并且给deletetemp赋值
    if(now->node_num==1)
    {
        if(p_point!=0){//这里要防止第一个路口的编号变成99（node_num==1时候）
            deleteduandian=1;
            now->no=99;//将编号变大，降低回来识别的优先级
        }
        if(cornertype==6){
            now->no=p_tt;
        }
    }
    ///////////*************///////////////
    ///////////下面这个switch是为了防止在到达终点的过程中回到起点

    if(beginsignal==1){
        switch (direction_tt%4) {
            case 0:{
                now->qian=0;
                break;
            }
            case 1:{
                now->right=0;
                break;
            }
            case 2:{
                now->hou=0;
                break;
            }
            case 3:{
                now->left=0;
                break;
            }
            default:break;
        }
    }    
    if(now->node_num>2){
        beginsignal=0;
    }
    //下面这个switch会记录点和点的连接关系，并记录第一个view值
    switch (direction_tt%4) {
        case 1:
            last->next_left=now;
            now->next_right=last;
            now->right_view = max_node_view();
        break;
        case 2:
            last->next_qian=now;
            now->next_hou=last;
            now->hou_view = max_node_view();
        break;
        case 3:
            last->next_right=now;
            now->next_left=last;
            now->left_view = max_node_view();
        break;
        case 0:
            last->next_hou=now;
            now->next_qian=last;
            now->qian_view = max_node_view();
        break;
    }
    //下面这个switch是用来完成go指针的指向,同时再做一次view的赋值操作，这里赋值的是出路口的第二个view，同时返回一个相对的转向方向
    switch(direction_tt%4){
        case 0:{ //当前方向向后
            if(now->right==1){
                flag_zhuanxiang = 0;  //相对左转
                go = now->next_right;
                now->right_view = max_node_view();
                last = now;	
                //signal=0;
                return flag_zhuanxiang;
            }
            if(now->hou==1){
                flag_zhuanxiang = 2;  //相对直转
                go = now->next_hou;
                now->hou_view = max_node_view();
                last = now;	
                //signal=2;
                return flag_zhuanxiang;			
            }
            if(now->left==1){
                flag_zhuanxiang = 1;  //相对右转
                go = now->next_left;
                now->left_view = max_node_view();
                last = now;
                //signal=1;
                return flag_zhuanxiang;
            }
            if(now->qian == 1){
                flag_zhuanxiang = 3;  //相对掉头
                go = now->next_qian;
                now->qian_view = max_node_view();
                last = now;
                //signal=3;
                return flag_zhuanxiang;
            }
        break;}
        case 1:{ //当前方向向左
            if(now->hou == 1){
                flag_zhuanxiang = 0;  //相对左转
                go = now->next_hou;
                now->hou_view = max_node_view();
                last = now;
                //signal=0;
                return flag_zhuanxiang;
            }
            if(now->left==1){
                flag_zhuanxiang = 2;  //相对直转
                go = now->next_left;
                now->left_view = max_node_view();
                last = now;		
                //signal=2;
                return flag_zhuanxiang;			
            }
            if(now->qian== 1){
                flag_zhuanxiang = 1;  //相对右转
                go = now->next_qian;
                now->qian_view = max_node_view();
                last = now;
                //signal=1;
                return flag_zhuanxiang;
            }
            if(now->right == 1){
                flag_zhuanxiang = 3;  //相对掉头
                go = now->next_right;
                now->right_view = max_node_view();
                last = now;
                //signal=3;
                return flag_zhuanxiang;
            }
        break;}
        case 2:{ //当前方向向前
            if(now->left == 1){
                flag_zhuanxiang = 0;  //相对左转
                go = now->next_left;
                now->left_view = max_node_view();
                last = now;
                //signal=0;
                return flag_zhuanxiang;
            }
            if(now->qian==1){
                flag_zhuanxiang = 2;  //相对直转
                go = now->next_qian;
                now->qian_view = max_node_view();
                last = now;	
                //signal=2;
                return flag_zhuanxiang;				
            }
            if(now->right== 1){
                flag_zhuanxiang = 1;  //相对右转
                go = now->next_right;
                now->right_view = max_node_view();
                last = now;
                //signal=1;
                return flag_zhuanxiang;
            }
            if(now->hou == 1){
                flag_zhuanxiang = 3;  //相对掉头
                go = now->next_hou;
                now->hou_view = max_node_view();
                last = now;
                //signal=3;
                return flag_zhuanxiang;
            }
        break;}
        case 3:{ //当前方向向右
            if(now->qian == 1){
                flag_zhuanxiang = 0;  //相对左转
                go = now->next_qian;
                now->qian_view = max_node_view();
                last = now;
                //signal=0;
                return flag_zhuanxiang;
            }
            if(now->right==1){
                flag_zhuanxiang = 2;  //相对直转
                go = now->next_right;
                now->right_view = max_node_view();
                last = now;	
                //signal=2;
                return flag_zhuanxiang;				
            }
            if(now->hou== 1){
                flag_zhuanxiang = 1;  //相对右转
                go = now->next_hou;
                now->hou_view = max_node_view();
                last = now;
                //signal=1;
                return flag_zhuanxiang;
            }
            if(now->left == 1){
                flag_zhuanxiang = 3;  //相对掉头
                go = now->next_left;
                now->left_view = max_node_view();
                last = now;
                //signal=3;
                return flag_zhuanxiang;
            }
        break;}
        default:break;
    }
    //这里返回的是一个相对方向
    return 88;
}

//寻找当前节点访问值的最大值
int max_node_view(void){
	int temp=0;
	if((now->left_view > temp)&&(now->left_view!=99)){
			 temp = now->left_view;
	}
	if((now->qian_view>temp)&&(now->qian_view!=99)){
			temp = now->qian_view;
	}
	if((now->right_view > temp)&&(now->right_view!=99)){
		temp = now->right_view;
	}
	if((now->hou_view > temp)&&(now->hou_view!=99)){
			 temp = now->hou_view;
	}
	temp ++;
	return temp;
}

//返回大于零的最小节点，这里本身就是在有路可走的前提下设置的最小节点,这里根据direction_tt来判断十字路口对相同view的优先级判定
//优先级左转>直行>右转>调头
int get_min_node_view(void) {
	int temp = 100, record = 1;
	switch (direction_tt % 4)
	{
	case 0://向后
	{
		if ((now->qian)&&(now->next_qian->node_num!=1))
		{//S
			if (temp >= now->qian_view)
			{
				record = 2;
				temp = now->qian_view;
			}
		}
		if ((now->left)&&(now->next_left->node_num!=1))
		{//L
			if (temp >= now->left_view)
			{
				record = 1;
				temp = now->left_view;
			}
		}
		if ((now->hou)&&(now->next_hou->node_num!=1))
		{//B
			if (temp >= now->hou_view)
			{
				record = 0;
				temp = now->hou_view;
			}
		}
        if ((now->right)&&(now->next_right->node_num!=1))
		{//R
			if (temp >= now->right_view)
			{
				record = 3;
				temp = now->right_view;
			}
		}
		break;
	}
	case 1://向左
	{
        if ((now->right)&&(now->next_right->node_num!=1))
		{//R
			if (temp >= now->right_view)
			{
				record = 3;
				temp = now->right_view;
			}
		}
        if ((now->qian)&&(now->next_qian->node_num!=1))
		{//S
			if (temp >= now->qian_view)
			{
				record = 2;
				temp = now->qian_view;
			}
		}
		if ((now->left)&&(now->next_left->node_num!=1))
		{//L
			if (temp >= now->left_view)
			{
				record = 1;
				temp = now->left_view;
			}
		}
		if ((now->hou)&&(now->next_hou->node_num!=1))
		{//B
			if (temp >= now->hou_view)
			{
				record = 0;
				temp = now->hou_view;
			}
		}
		break;
	}
	case 2://向前
	{
		if ((now->hou)&&(now->next_hou->node_num!=1))
		{//B
			if (temp >= now->hou_view)
			{
				record = 0;
				temp = now->hou_view;
			}
		}
		if ((now->right)&&(now->next_right->node_num!=1))
		{//R
			if (temp >= now->right_view)
			{
				record = 3;
				temp = now->right_view;
			}
		}
		if ((now->qian)&&(now->next_qian->node_num!=1))
		{//S
			if (temp >= now->qian_view)
			{
				record = 2;
				temp = now->qian_view;
			}
		}
		if ((now->left)&&(now->next_left->node_num!=1))
		{//L
			if (temp >= now->left_view)
			{
				record = 1;
				temp = now->left_view;
			}
		}
		break;
	}
	case 3://向右
	{
		if ((now->left)&&(now->next_left->node_num!=1))
		{//L
			if (temp >= now->left_view)
			{
				record = 1;
				temp = now->left_view;
			}
		}
		if ((now->hou)&&(now->next_hou->node_num!=1))
		{//B
			if (temp >= now->hou_view)
			{
				record = 0;
				temp = now->hou_view;
			}
		}
		if ((now->right)&&(now->next_right->node_num!=1))
		{//R
			if (temp >= now->right_view)
			{
				record = 3;
				temp = now->right_view;
			}
		}
        if ((now->qian)&&(now->next_qian->node_num!=1))
		{//S
			if (temp >= now->qian_view)
			{
				record = 2;
				temp = now->qian_view;
			}
		}
		break;
	}
	}
	return record;
}


//计算有几个分叉点
void calc_node_num(void){
	int num=0;
	if (now->qian){
		num++;
	}
	if(now->hou){
		num++;
	}
	if(now->left){
		num++;
	}
	if(now->right){
		num++;
	}
	now->node_num = num;
}

//这个函数用于获得get_qian,get_hou,get_left,get_right，判断路口4个方向是否有路
void get_absolute_dir(void)
{
    int dirtemp=direct%4;
	switch (cornertype) {
	case 1://左转路口
	{
		if (dirtemp == 1)//左进
		{
			get_qian = 0; 
			get_hou = 1; 
			get_left = 0;
			get_right = 1;
		}
		if (dirtemp == 2)//直进
		{
			get_qian = 0;
			get_hou = 1;
			get_left = 1;
			get_right = 0;
		}
		if (dirtemp == 3)//右进
		{
			get_qian = 1;
			get_hou = 0;
			get_left = 1;
			get_right = 0;
		}
		if (dirtemp == 0)//反进
		{
			get_qian = 1;
			get_hou = 0;
			get_left = 0;
			get_right = 1;
		}
		break;
	}
	case 2://左T路口
	{
		if (dirtemp == 1)//左进
		{
			get_qian = 0;
			get_hou = 1;
			get_left = 1;
			get_right = 1;
		}
		if (dirtemp == 2)//直进
		{
			get_qian = 1;
			get_hou = 1;
			get_left = 1;
			get_right = 0;
		}
		if (dirtemp == 3)//右进
		{
			get_qian = 1;
			get_hou = 0;
			get_left = 1;
			get_right = 1;
		}
		if (dirtemp == 0)//反进
		{
			get_qian = 1;
			get_hou = 1;
			get_left = 0;
			get_right = 1;
		}
		break;
	}
	case 3://右转路口
	{
		if (dirtemp == 1)//左进
		{
			get_qian = 1;
			get_hou = 0;
			get_left = 0;
			get_right = 1;
		}
		if (dirtemp == 2)//直进
		{
			get_qian = 0;
			get_hou = 1;
			get_left = 0;
			get_right = 1;
		}
		if (dirtemp == 3)//右进
		{
			get_qian = 0;
			get_hou = 1;
			get_left = 1;
			get_right = 0;
		}
		if (dirtemp == 0)//反进
		{
			get_qian = 1;
			get_hou = 0;
			get_left = 1;
			get_right = 0;
		}
		break;
	}
	case 4://右T路口
	{
		if (dirtemp == 1)//左进
		{
			get_qian = 1;
			get_hou = 0;
			get_left = 1;
			get_right = 1;
		}
		if (dirtemp == 2)//直进
		{
			get_qian = 1;
			get_hou = 1;
			get_left = 0;
			get_right = 1;
		}
		if (dirtemp == 3)//右进
		{
			get_qian = 0;
			get_hou = 1;
			get_left = 1;
			get_right = 1;
		}
		if (dirtemp == 0)//反进
		{
			get_qian = 1;
			get_hou = 1;
			get_left = 1;
			get_right = 0;
		}
		break;
	}
	case 5://正T路口
	{
		if (dirtemp == 1)//左进
		{
			get_qian = 1;
			get_hou = 1;
			get_left = 0;
			get_right = 1;
		}
		if (dirtemp == 2)//直进
		{
			get_qian = 0;
			get_hou = 1;
			get_left = 1;
			get_right = 1;
		}
		if (dirtemp == 3)//右进
		{
			get_qian = 1;
			get_hou = 1;
			get_left = 1;
			get_right = 0;
		}
		if (dirtemp == 0)//反进
		{
			get_qian = 1;
			get_hou = 0;
			get_left = 1;
			get_right = 1;
		}
		break;
	}
	case 6://终点
	{
		if (dirtemp == 1)//左进
		{
			get_qian = 0;
			get_hou = 0;
			get_left = 0;
			get_right = 1;
		}
		if (dirtemp == 2)//直进
		{
			get_qian = 0;
			get_hou = 1;
			get_left = 0;
			get_right = 0;
		}
		if (dirtemp == 3)//右进
		{
			get_qian = 0;
			get_hou = 0;
			get_left = 1;
			get_right = 0;
		}
		if (dirtemp == 0)//反进
		{
			get_qian = 1;
			get_hou = 0;
			get_left = 0;
			get_right = 0;
		}
		break;
	}
	case 7://断口
	{
		if (dirtemp == 1)//左进
		{
			get_qian = 0;
			get_hou = 0;
			get_left = 0;
			get_right = 1;
		}
		if (dirtemp == 2)//直进
		{
			get_qian = 0;
			get_hou = 1;
			get_left = 0;
			get_right = 0;
		}
		if (dirtemp == 3)//右进
		{
			get_qian = 0;
			get_hou = 0;
			get_left = 1;
			get_right = 0;
		}
		if (dirtemp == 0)//反进
		{
			get_qian = 1;
			get_hou = 0;
			get_left = 0;
			get_right = 0;
		}
		break;
	}
	case 8://十字路口
	{
		get_qian = 1;
		get_hou = 1;
		get_left = 1;
		get_right = 1;
		break;
	}
	default:break;
    }
}


//计算返回的gogo数组
void gogocalculate(void)
{
    //signal = 5;//重点标志位无效化处理
    g_tt = 0;//初始化，在路径回溯时递增，记录每个转向指令
    tail = now;//更新终点坐标
    n_tt = p_tt;//更新实时追踪编号，p_t为当前节点编号(已更新为终点编号)，n_t初始化为终点编号
    while (1)
    {
        p_point = 0;//循环变量，用于遍历point数组
        nomin = n_tt;//
        while (p_point < all_point)
        {
            if ((point[p_point].next_hou == tail) || (point[p_point].next_right == tail) || (point[p_point].next_qian == tail) || (point[p_point].next_left == tail))
            {
                if (point[p_point].no < nomin)
                {
                    nomin = point[p_point].no;
                    point[p_point].next = tail;
                    hp = &point[p_point];//尾节点的前驱点
                    break;
                }
            }//从前遍历point里所有点，找到当前尾节点的上一个点，判断编号是否为最小
            p_point++;
        }
        n_tt = nomin;//相当于n_t = point[p_point].no，更新最后一个编号为尾节点的前驱点的编号
        tail = hp;//更新尾结点
        //0: 直行; 1 : 右转; 2 : 掉头; 3 : 左转; 7 : 结束标记
        //对比当前尾节点与上一个尾节点的位置关系，确定车运行到上一尾节点的相对转向方向
        if (hp->next_left == tail->next) {
            gogo[g_tt] = 3;
        }
        if (hp->next_qian == tail->next) {
            gogo[g_tt] = 0;
        }
        if (hp->next_right == tail->next) {
            gogo[g_tt] = 1;
        }
        if (hp->next_hou == tail->next) {
            gogo[g_tt] = 2;
        }
        g_tt++;//更新下一个转向
        if (tail == &point[0])//ok
        {
            break;
        }
    }
    //重置一些数据，不必要
    tail = &point[1];
    hp = tail;
    g_tt = 0;
}


//0: 前; 1 : 右; 2 : 后; 3 : 左; 7 : 结束标记(绝对方向)
//0: 直行; 1 : 右转; 2 : 掉头; 3 : 左转; 7 : 结束标记（相对方向）
void get_return_dir(void)
{
	int g_tt = 0;//数组储存相对方向，g_tt为循环变量
	while (1)
	{
		switch (gogo[g_tt])
		{
		case 1://右
		{
			switch (gogo[g_tt + 1])
			{
			case 1:gogo_relative[g_tt] = 0; break;
			case 2:gogo_relative[g_tt] = 1; break;
			case 3:gogo_relative[g_tt] = 2; break;
			case 0:gogo_relative[g_tt] = 3; break;
			default:break;
			}
			break;
		}
		case 2://后
		{
			switch (gogo[g_tt + 1])
			{
			case 1:gogo_relative[g_tt] = 3; break;
			case 2:gogo_relative[g_tt] = 0; break;
			case 3:gogo_relative[g_tt] = 1; break;
			case 0:gogo_relative[g_tt] = 2; break;
			default:break;
			}
			break;
		}
		case 3://左
		{
			switch (gogo[g_tt + 1])
			{
			case 1:gogo_relative[g_tt] = 2; break;
			case 2:gogo_relative[g_tt] = 3; break;
			case 3:gogo_relative[g_tt] = 0; break;
			case 0:gogo_relative[g_tt] = 1; break;
			default:break;
			}
			break;
		}
		case 0://前
		{
			switch (gogo[g_tt + 1])
			{
			case 1:gogo_relative[g_tt] = 1; break;
			case 2:gogo_relative[g_tt] = 2; break;
			case 3:gogo_relative[g_tt] = 3; break;
			case 0:gogo_relative[g_tt] = 0; break;
			default:break;
			}
			break;
		}
		default:
			break;
		}
		g_tt++;
		if (gogo[g_tt] == 7)
		{
			break;
		}
	}
}
