#ifndef __usermain_H
#define __usermain_H

#include "ALL_H.h"

//判断位置合法性函数,返回0合法，-1为不合法
int judge_position_legality(float position_in[3]);
//判断各轴角度合法性函数，返回0表示合法，-2为不合法
int judge_theta_legality(float* theta);
//判断离当前旋转角度最近的一组解
float calculate_min_distance(float* target_arr,float* now_arr);
//控制六轴电机旋转函数
static void six_joint_to_targetAngle(float* target_theta,uint8_t rad_flag,uint8_t* six_direction,uint16_t joint_speed);
//指令控制位移或者旋转函数,指令1,2,3代表X,Y,Z方向移动；4,5,6代表绕X,Y,Z轴旋转
int move_rotate_cmd(uint8_t cmd,float move,float rotate_angle,uint16_t joint_speed);
//主函数
void usermain(void);
#endif
