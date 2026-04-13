#ifndef __ALL_H
#define __ALL_H		


//头文件包含
#include "main.h"
#include "stdio.h"
#include "string.h"
#include "stdbool.h"
#include "stdlib.h"
#include "gpio.h"
#include "tim.h"
#include "math.h"

#include "arm_math.h"         //DSP库头文件
#include "Filter.h"           //Fir滤波器
#include "usart.h"

#include "Start.h"
#include "My_Can.h"
#include "lineplanning.h"
#include "rosserial.h"

#define Limit(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))
#define sqrt3 1.7320508f
#define one_sqrt3 0.57735027f
#define M_PI 3.14159265358979323846f
#define _2PI 6.283185307f
#define PI_2  1.5707963267948f



extern uint8_t rx_buffer[100];//接收数组
extern uint8_t rx_len; //接收到的数据长度

//变量集合
typedef struct
{
	uint16_t CAN_ID;
	uint8_t command_type;
	uint32_t target_value;
	uint8_t direction;
	float Control_Target;
	uint16_t rotate_speed;
}CANFD_Message;    //CAN通信消息结构体

typedef struct
{
	int joint_plan_speed[6][MAX_POINT_NUMS];    //计算出来自己看
	
}Six_Planning_Speed;  //直线路径规划，各轴速度

#endif
