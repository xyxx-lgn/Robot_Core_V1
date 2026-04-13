#include "rosserial.h"


/* === ROS串口通信相关全局变量 === */
char ros_command[200];             // 存储ROS命令
uint8_t ros_command_received = 0;  // 命令接收标志
int receive_ros_cnt = 0;           //接收计次变量，用于查看接受次数
int receive_ros_sum = 199;           //接收点的总数个数
float recive_ros_time[2]={0};      //ros接收指令时间，recive_ros_time[1]为上一次时间，recive_ros_time[0]为此次时间


//存储所有路径点角度解数组
extern float all_point_theta[MAX_POINT_NUMS][6];
//各轴输出轴的速度存储
extern uint16_t path_six_speed[6][MAX_POINT_NUMS]; //单位：转/分
//速度限幅值
extern uint16_t six_joint_max_speed[6];
//各轴运动运动间隔时间存储
extern uint16_t all_point_time[6][MAX_POINT_NUMS]; //单位: 毫秒

/* === ROS命令处理函数 === */
void process_ros_command(char* command) 
{
    char response[100];    //接收信息并打印发给ROS端查看
	static int now_index = 0;
	static float begin_angle[6] = {0,0,0,0,0,0};   //记录起始角度
    
    // 1. 初始化命令: INIT
    if (strcmp(command, "INIT\n") == 0) 
	{
//        HAL_UART_Transmit(&huart2, (uint8_t*)response, strlen(response), 100);
    }
    
    // 2. 关节角度命令: J_角度1_角度2_角度3_角度4_角度5_角度6
    else if (strncmp(command, "J_", 2) == 0) 
	{
	    receive_ros_cnt++;
        float angles[6];
        
        // 解析命令： 当前点的下标(从1开始) 点的总数 发送的时间（单位：秒） 6个角度（单位：度）
        sscanf(command, "J_%d_%d_%f_%f_%f_%f_%f_%f_%f", 
			   &now_index,&receive_ros_sum,&recive_ros_time[0],
               &angles[0], &angles[1], &angles[2],
               &angles[3], &angles[4], &angles[5]);
        
		//angles[1]，即关节2要加上90度，因为ros模型里面是-90~90，实际是0~180
		angles[1] += 90;
		
		//将六个角度都标定到0-360
		for(uint8_t i=0;i<6;i++)
		{
			while(angles[i]>360) angles[i]-=360;
			while(angles[i]<0)   angles[i]+=360;
		}
		
		//计算每个点的时间差，单位:(s)
		float time_diff = 0;
		
		//当前时间 - 上一个点位的时间
		time_diff = recive_ros_time[0] - recive_ros_time[1];
		
		float joint_speed_temp = 0;    //临时存储关节速度值
		
		if(receive_ros_cnt == 1)
		{   //存下起始角度值
			memcpy(begin_angle,angles,6*sizeof(float));
		}
		
		//接收角度和速度(跳过第一个点,第一个点位是起始角度，没意义),now_index从1开始
		else if(receive_ros_cnt>1)
		{
			for(uint8_t i=0;i<6;i++)
			{
				//接收角度值
				all_point_theta[receive_ros_cnt-2][i] = angles[i];
				
				//计算速度值
				if(receive_ros_cnt == 2)
				{
					joint_speed_temp = (angles[i] - begin_angle[i])/time_diff;
				}
				else
				{
					joint_speed_temp = (angles[i] - all_point_theta[receive_ros_cnt-3][i])/time_diff;
				}
				
				//速度值处理
				if(joint_speed_temp<0)
					joint_speed_temp = -joint_speed_temp;
				
				if(joint_speed_temp>(int)joint_speed_temp+0.05)
					path_six_speed[i][receive_ros_cnt-2] = joint_speed_temp+1;
				else
					path_six_speed[i][receive_ros_cnt-2] = joint_speed_temp;
				
				//限幅处理
				if(path_six_speed[i][receive_ros_cnt-2]>six_joint_max_speed[i])
					path_six_speed[i][receive_ros_cnt-2] = six_joint_max_speed[i];				
			}
		}
		
		//记录上次时间
		recive_ros_time[1] = recive_ros_time[0];
        
//		//复制命令,应答处理
//		strncpy(response, command, 100);
//        // 发送响应
//        HAL_UART_Transmit(&huart2, (uint8_t*)response, strlen(response), 100);
    }
}


/*
发送关节状态到ROS
	参数：float* angles     真实的六轴角度值
	参数：uint8_t rad_flag  是否为弧度，1表示为弧度，0表示为角度
*/
void send_to_ros(float* receive_angles,uint8_t rad_flag)
{
	char send_msg[100];
	float angles[6];   //接收角度值
	
	//弧度转角度
	if(rad_flag == 1)  //输入的角度已经满足0-360，不需要再进行一次判断和归一化操作
	{
		for(uint8_t i=0;i<6;i++)
			angles[i] = receive_angles[i]*57.2957795f;
	}
	
	
	angles[1] = receive_angles[1]-90.0f;
	
	//再将0-360度角度化为-180~180，因为1，4，6角度限制为-180~180
	//2，3，5角度限制为-90~90(关节2在ROS端初始角度为0，因此也是-90~90)
	for(uint8_t i=0;i<6;i++)
	{
		if(i==0 || i==3 || i==5)
		{
			if(receive_angles[i]>180.0f)
				angles[i] = receive_angles[i] - 360.0f;
			else
				angles[i] = receive_angles[i];
		}
		else
		{		//2,3,5的角度应该只有-90~90
			if(i==1) //对第二轴角度进行减90操作，因为ROS端的初始角度为0
			{
				angles[i] = receive_angles[i] - 90.0f;
				if(angles[i]>90.0f)
					angles[i] -= 360.0f;
			}
			else
			{
				if(receive_angles[i]>90.0f)
					angles[i] = receive_angles[i] - 360.0f;
				else
					angles[i] = receive_angles[i];
			}
		}
	}
	
	//合成消息格式并发送
	
}

