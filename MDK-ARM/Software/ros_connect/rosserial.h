#ifndef __ROSSERIAL_H
#define __ROSSERIAL_H

#include "ALL_H.h"

uint8_t Command_Write(uint8_t* data,uint8_t lenth); //向环形缓冲区写数据
uint8_t Command_GetCommand(void);  //从环形缓冲区解析命令

void process_ros_command(char* command);        //接收ROS端的控制信号
void send_to_ros(float* receive_angles,uint8_t rad_flag);  //反馈关节位置给ROS
#endif

