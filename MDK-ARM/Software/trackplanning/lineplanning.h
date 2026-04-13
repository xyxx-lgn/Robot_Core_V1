#ifndef __LinePlanning_H
#define __LinePlanning_H		

#define MAX_PATH_LENTH     300     //最大轨迹长度，单位：mm
#define POINT_PATH_GAP     2       //路径点间隔，单位：mm

#define MAX_PATH_SPEED    100       //轨迹规划运动速度，单位：mm/s

#define MAX_POINT_NUMS    MAX_PATH_LENTH/POINT_PATH_GAP   //最大轨迹规划点个数

//头文件包含
#include "main.h"
#include "ALL_H.h"


int line_planning(float* end_position,float usetime);


#endif
