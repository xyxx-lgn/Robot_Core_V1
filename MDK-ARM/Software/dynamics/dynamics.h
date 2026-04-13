#ifndef __DYNAMICS_H
#define __DYNAMICS_H

#include "Kinematics.h"

// 连杆动力学参数
typedef struct {
    float mass;          // 质量 (kg) - 从URDF获取
    float com[3];        // 质心位置 (x, y, z) - 在连杆坐标系中
    float inertia[3];    // 惯性矩 (ixx, iyy, izz)
} LinkDynamics;

// 机械臂动力学模型
typedef struct {
    LinkDynamics links[6];  // 6个连杆
    float g;                // 重力加速度 9.81 m/s2
    float gravity_vector[3]; // 重力方向，通常[0, 0, -9.81]
} RobotDynamics;

// 初始化函数
void Dynamics_Init(RobotDynamics* dyn);

// 简化版重力补偿（快速计算）
void Simple_Gravity_Compensation(float theta[6], float torques[6]);

#endif
