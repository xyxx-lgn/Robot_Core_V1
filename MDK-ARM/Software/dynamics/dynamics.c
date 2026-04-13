#include "dynamics.h"
#include "math.h"



// 从URDF初始化参数
void Dynamics_Init(RobotDynamics* dyn)
{
    // 重力参数
    dyn->g = 9.81f;
    dyn->gravity_vector[0] = 0.0f;
    dyn->gravity_vector[1] = 0.0f;
    dyn->gravity_vector[2] = -9.81f;
    
    // 从URDF获取的参数
    // Link1 (包含电机1)
    dyn->links[0].mass = 0.4533f;
    dyn->links[0].com[0] = -0.0003599f;    // x
    dyn->links[0].com[1] = -0.00306453f;   // y
    dyn->links[0].com[2] = -0.06319092f;   // z
    dyn->links[0].inertia[0] = 0.00041636f; // ixx
    dyn->links[0].inertia[1] = 0.00039077f; // iyy
    dyn->links[0].inertia[2] = 0.00044944f; // izz
    
    // Link2 (包含电机2)
    dyn->links[1].mass = 0.40621f;
    dyn->links[1].com[0] = 0.02030668f;
    dyn->links[1].com[1] = 2.23e-06f;
    dyn->links[1].com[2] = -0.00367951f;
    dyn->links[1].inertia[0] = 0.00021869f;
    dyn->links[1].inertia[1] = 0.00103088f;
    dyn->links[1].inertia[2] = 0.00100569f;
    
    // Link3 (包含电机3)
    dyn->links[2].mass = 0.36674f;
    dyn->links[2].com[0] = 0.00751368f;
    dyn->links[2].com[1] = 0.00103891f;
    dyn->links[2].com[2] = -0.00535504f;
    dyn->links[2].inertia[0] = 0.00015645f;
    dyn->links[2].inertia[1] = 0.00033707f;
    dyn->links[2].inertia[2] = 0.00032885f;
    
    // Link4 (包含电机4)
    dyn->links[3].mass = 0.27562f;
    dyn->links[3].com[0] = 9.723e-05f;
    dyn->links[3].com[1] = 0.00683849f;
    dyn->links[3].com[2] = -0.1076473f;
    dyn->links[3].inertia[0] = 0.00040861f;
    dyn->links[3].inertia[1] = 0.00037134f;
    dyn->links[3].inertia[2] = 0.00014844f;
    
    // Link5 (包含电机5)
    dyn->links[4].mass = 0.28341f;
    dyn->links[4].com[0] = 0.00094978f;
    dyn->links[4].com[1] = -0.01056631f;
    dyn->links[4].com[2] = 0.01706826f;
    dyn->links[4].inertia[0] = 0.00030836f;
    dyn->links[4].inertia[1] = 0.00012257f;
    dyn->links[4].inertia[2] = 0.0003151f;
    
    // Link6 (包含电机6)
    dyn->links[5].mass = 0.16198f;
    dyn->links[5].com[0] = 0.00028592f;
    dyn->links[5].com[1] = 0.00053626f;
    dyn->links[5].com[2] = 0.07615272f;
    dyn->links[5].inertia[0] = 4.761e-05f;
    dyn->links[5].inertia[1] = 4.846e-05f;
    dyn->links[5].inertia[2] = 6.375e-05f;
}

float gravity_factor1 = 1.5f;
float gravity_factor2 = 0.8f;

// 简化版重力补偿 - 基于三角函数近似
void Simple_Gravity_Compensation(float theta[6], float torques[6])
{
    // 参数说明：
    // theta[0]-theta[5]: 关节1-6的角度（弧度）
    // torques[0]-torques[5]: 输出的重力矩（Nm）
    
    // 关节1：基座旋转关节
    // 主要受后面所有连杆的影响，与关节2、3角度相关
    torques[0] = 0.0f;  // 关节1通常不受重力影响（旋转轴垂直）
    
    // 关节2：肩关节 - 最重要！
    // 公式: τ2 = K2_1*sin(θ2) + K2_2*sin(θ2+θ3)
    torques[1] = gravity_factor1 * sin(theta[1]) + gravity_factor2 * sin(theta[1] + theta[2]);
    
    // 关节3：肘关节
    // 公式: τ3 = K3*sin(θ2+θ3)
    torques[2] = 0.6f * sin(theta[1] + theta[2]);
    
    // 关节4：手腕1
    // 受后面连杆影响较小
    torques[3] = 0.1f * sin(theta[3]);
    
    // 关节5：手腕2
    torques[4] = 0.05f * sin(theta[4]);
    
    // 关节6：末端旋转
    torques[5] = 0.0f;  // 基本不受重力影响
}
