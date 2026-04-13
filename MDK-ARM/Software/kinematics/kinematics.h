#ifndef __Kinematics_H
#define __Kinematics_H		






//头文件包含
#include "main.h"
#include "math.h"
#include "ALL_H.h"
#include "arm_math.h"         //DSP库头文件


extern float theta_value_Init[6];
extern float theta_value[6];

//矩阵相乘函数
static void multiplyMatrices(float* firstMatrix,float* secondMatrix,float* result,int n);
//正运动学单个变换矩阵求解函数
static void forward_singleT_transform(float theta,float T[4][4],int num);
//正运动学函数调用
void forward_calculate_pose_position(float* theta,float pose[3][3],float* position);

//逆运动学角度方程求解
static void solve_line_circle_eq(float m,float n,float e,float sin_cos_theta[2][2]);
//角度求解
static void calculate_theta3(float r,float* theta3);
static void calculate_theta2(float g3,float* f123,float* theta2);
static void calculate_theta1(float* p,float* f123,float theta2,float* theta1);
static void calculate_theta456(float theta1,float theta2,float theta3,float R06[3][3],int* num,float theta456[2][3]);
//逆运动学函数调用
int inv_calculate_theta123456(float* P,float R06[3][3],int* num,float theta123456[8][6]);
//XYZ轴旋转使用
void XYZ_Rotate_Matrices(uint8_t type,float angle,float in_pose[3][3],float out_pose[3][3]);
#endif
