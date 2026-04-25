#include "usermain.h"
#include "Kinematics.h"
#include "My_Can.h"
#include "dynamics.h"


#define Default_rotate_speed 3        //默认输出轴旋转速度


extern CANFD_Message CanFD_Message;     //CAN消息结构体
extern uint8_t CANFD_TxData[8];
extern uint8_t CANFD_RxData[8];
//路径点的个数
extern int path_point_nums;
//存储所有路径点角度解数组
extern float all_point_theta[MAX_POINT_NUMS][6];
//各轴输出轴的速度存储
extern uint16_t path_six_speed[6][MAX_POINT_NUMS]; //单位：转/分
//各点运动运动间隔时间存储
extern uint16_t all_point_time[MAX_POINT_NUMS]; //单位: 毫秒
extern uint16_t one_time;

uint32_t time_sum = 0;
uint8_t start_flag = 0;
uint8_t test_joint = 3;   //轨迹规划测试关节

#define Test_Motor_Num 6                //测试电机数量


// 重力补偿相关
RobotDynamics arm_dynamics;
uint8_t gravity_comp_enabled = 0;  // 重力补偿使能标志
float gravity_torques[6];          // 重力力矩数组


//ros串口通信相关变量
uint8_t rosserial_enabled = 0;     //ros通信使能标志
extern char ros_command[200];         // 存储ROS命令
extern volatile uint8_t ros_command_received;  // 命令接收标志
extern int receive_ros_cnt;           //ROS结收点位标志
extern int receive_ros_sum;           //接收点的总数个数

/*
函数功能：
	判断目标位置是否超出机械臂可达区域(可以将DH参数和关节角度合法值发给AI计算)
参数：
	float position[3]     坐标XYZ值
返回值：
	0    表示位置合法
	其他 位置不合法
*/
int judge_position_legality(float position_in[3])
{
	static float len_max = 85644.8f;  //机械臂可达到的最大值 70225(82%) 75625(88%) 85644.8(100%)
	
	//x*x+y*y+z*z;
	float multiply_len = position_in[0]*position_in[0]+position_in[1]*position_in[1]+position_in[2]*position_in[2];
	
	//当,下界<=x*x+y*y+z*z<=上界,合法
	if(multiply_len>len_max)   //不合法
		return -1;
	else                                               //合法
		return 0;
}

float six_legality_theta[6][2] =
{{-3.1417f, 3.1417f},{-0.0001f, 3.1417f},{-1.5708f,1.5708f},
 {-3.1417f, 3.1417f},{-1.5708f, 1.5708f},{-3.1417f, 3.1417f}};

/*
函数功能：
	判断求得的解中各轴弧度是否合法，不合法的解舍去
参数：
	float* theta     传入theta123456[8][6],
					使用时judge_theta_legality[i],一组一组解判断
返回值：
	0    表示该解各轴弧度都合法
	其他 表示该解存在轴的弧度不合法
*/
int judge_theta_legality(float* theta)
{
	for(uint8_t i=0;i<6;i++)
	{
		if(theta[i]>six_legality_theta[i][1] || theta[i]<six_legality_theta[i][0])
			return -2;   //存在某个角度不合法
	}
	return 0;    //角度合法
}

/*
函数功能：
	求出每组解各轴距离目标的绝对值之和，用于选出移动距离最短的解
参数：
	float* target_arr     传入legality_theta1233456[8][6]的某组解的首地址，
						  比如传入第一组解首地址legality_theta1233456[0]
	float* now_arr		  传入当前六轴的弧度值，receive_theta_value[6]，
						  传参传入receive_theta_value
返回值：
	当前这组解的六轴差值之和
*/
float calculate_min_distance(float* target_arr,float* now_arr)
{
	float result = 0.0f;
	for(uint8_t i =0;i<6;i++)
	{
		if(fabsf(fabsf(target_arr[i]) - PI)<0.0001f) //求解位置为PI或者-PI
		{
			if(fabsf(target_arr[i] - now_arr[i])>fabsf(-target_arr[i] - now_arr[i]))
			{
				result += fabsf(-target_arr[i] - now_arr[i]);
				target_arr[i] = -target_arr[i];
			}
			else
				result += fabsf(target_arr[i] - now_arr[i]);
		}
		else
			result += fabsf(target_arr[i] - now_arr[i]);
	}
	return result;    //返回六轴的差的绝对值
}

/*
函数功能：
	发出六轴的目标角度，控制六轴到达设定角度
参数：
	float* target_theta   传入六轴目标角度的首地址,legality_theta1233456[8][6]
						  比如传入第一组解首地址legality_theta1233456[0]
	uint8_t rad_flag      传入弧度值标志位，为1时传入弧度值，0是传入为角度值
	uint8_t* six_direction存储六轴的方向信息,传入六轴方向数组的首地址
	uint16_t joint_speed  传入六轴旋转速度值，指的是输出轴的速度值
返回值：
	None
*/
static void six_joint_to_targetAngle(float* target_theta,uint8_t rad_flag,uint8_t* six_direction,uint16_t joint_speed)
{
	float see_angle[6];

	if(rad_flag == 1)        //传入为弧度值,target_theta内值为-PI~PI
	{	//弧度转角度系数
		float six_angle_to_rad_factors = 57.2957795f;
		for(uint8_t i=0;i<6;i++)
		{
			target_theta[i] *= six_angle_to_rad_factors;  //将弧度转化为角度值
		}
		for(uint8_t i=0;i<6;i++)
		{   //将角度限制在0-360度
			while(target_theta[i]>360.0f) target_theta[i] -= 360.0f;
			while(target_theta[i]<0.0f) target_theta[i] += 360.0f;
		}
	}
	else if(rad_flag == 0)   //传入为角度值
	{
		for(uint8_t i=0;i<6;i++)
		{   //将角度限制在0-360度
			while(target_theta[i]>360.0f) target_theta[i] -= 360.0f;
			while(target_theta[i]<0.0f) target_theta[i] += 360.0f;
		}
	}
	
	for(uint8_t i=0;i<6;i++)
		see_angle[i] = target_theta[i];

	//发送控制指令给六轴
	for(uint8_t i=0;i<6;i++)
	{
		CAN_Send_Motor(i+1,4,target_theta[i],six_direction[i],joint_speed);
	}
	
	//等待六轴都到达目标角度
	uint8_t can_cmd_type = 0xff;
	uint8_t finish_flag = 0;
	float receive_theta_value[6];
	do
	{
		finish_flag = 0; //当六轴都到达初始角度才跳出
		//获取六轴角度值，等待回到初始角度
		for(uint8_t i=0;i<6;i++)
		{
			CAN_Send_Motor(i+1,5,0,0,0);
			do
			{
				if(RxHeader.Identifier == 0x21+i)
					can_cmd_type = CanFD_Message.command_type;
			}while(can_cmd_type!=5);
				receive_theta_value[i] = CanFD_Message.Control_Target;  
				while(receive_theta_value[i]>360.0f) receive_theta_value[i] -= 360.0f;
				while(receive_theta_value[i]<0.0f) receive_theta_value[i] += 360.0f;
				six_direction[i] = CanFD_Message.direction;
				can_cmd_type = 0xff;
		
			//如果到达了初始角度
			if(fabs(receive_theta_value[i] - see_angle[i])<0.1f)
				finish_flag++;
		}
	
	}while(finish_flag!=6);
}


/*
函数功能：
	用于位移和旋转控制
参数：
	uint8_t cmd           控制指令，用于状态控制
	float move			  移动距离，单位m
	float rotate_angle    旋转角度，单位度
	int joint_speed       旋转速度控制，单位rad/s
*/

int move_rotate_cmd(uint8_t cmd,float move,float rotate_angle,uint16_t joint_speed)
{
	uint8_t can_type = 0xff;          //can接收指令,用于判断是否成功接收
	float receive_theta_value[6];     //接收六个关节弧度数组
	uint8_t six_direction[6];        //接收六轴方向信息
	float pose[3][3];                 //最终变换矩阵的姿态
	float position[3];                //终变换矩阵的位置
	
	//先读取6个电机的弧度
	for(uint8_t i =0;i<Test_Motor_Num;i++)
	{
		CAN_Send_Motor(i+1,5,0,0,0);    //发送指令5，电机接收到后发送当前电机角度
		
		do
		{
			if(RxHeader.Identifier == 0x21+i)
				can_type = CanFD_Message.command_type;
		}while(can_type != 5);          //判断是否接收到，若接收到指令1，则成功接收                                                          
		receive_theta_value[i] = CanFD_Message.Control_Target*0.01745329f;  //将角度转换为弧度;
		six_direction[i] = CanFD_Message.direction;
		can_type = 0xff;
	}
	
	//运用正运动学获得当前角度下的位姿
	forward_calculate_pose_position(receive_theta_value,pose,position);
	
	float temp_pose[3][3];  //计算旋转后姿态的临时变量
	//根据指令来计算新的位姿，变换矩阵
	switch(cmd)
	{
		case 1://沿X轴运动
			position[0] += move;
			break;
		case 2://沿Y轴运动
			position[1] += move;
			break;
		case 3://沿Z轴运动
			position[2] += move;
			break;	
		case 4://绕X轴旋转
			XYZ_Rotate_Matrices(1,rotate_angle,pose,temp_pose);
			for(uint8_t i=0;i<3;i++)
			{
				for(uint8_t j=0;j<3;j++)
					pose[i][j] = temp_pose[i][j];
			}
			break;	
		case 5://绕Y轴旋转
			XYZ_Rotate_Matrices(2,rotate_angle,pose,temp_pose);
			for(uint8_t i=0;i<3;i++)
			{
				for(uint8_t j=0;j<3;j++)
					pose[i][j] = temp_pose[i][j];
			}
			break;
		case 6://绕Z轴旋转
			XYZ_Rotate_Matrices(3,rotate_angle,pose,temp_pose);
			for(uint8_t i=0;i<3;i++)
			{
				for(uint8_t j=0;j<3;j++)
					pose[i][j] = temp_pose[i][j];
			}
			break;
	}
	
	//检查当前位置是否合法，机械臂是否能到达
	if(judge_position_legality(position) != 0) //返回非0,位置不合法
		return -1;     //位置不合法返回值
	
	//逆运动学求解角度
	int result_nums = 0;        //求的的解个数
	float theta123456[8][6];    //求解的六轴弧度值
	
	//求解出六轴角度值
	inv_calculate_theta123456(position,pose,&result_nums,theta123456);
	
	int legality_nums = 0;                //合法的解的数量
	float legality_theta1233456[8][6];    //合法的六轴弧度值
	
	//判断角度是否合法,(是否在轴可到达范围)
	for(uint8_t i =0;i<result_nums;i++)
	{
		if(judge_theta_legality(theta123456[i])==0)  //如果当前角度值合法
		{
			for(uint8_t j=0;j<6;j++)
				legality_theta1233456[legality_nums][j] = theta123456[i][j];
			legality_nums++;
		}
	}
	
	//检查是否存在一组合法解
	if(legality_nums == 0)
		return -2;    //表示所有解都不合法
	else    //若存在一组解以上则判断哪组解运动距离最短
	{
		float min_distance = calculate_min_distance(legality_theta1233456[0],receive_theta_value);
		float temp_distance;
		int min_distance_index = 0;
		for(uint8_t i=1;i<legality_nums;i++)
		{
			temp_distance = calculate_min_distance(legality_theta1233456[i],receive_theta_value);
			if(min_distance>temp_distance)
			{
				min_distance = temp_distance;
				min_distance_index = i;
			}
		}
		
		//获得最短路径解的首地址
		float* target_theta123456 = legality_theta1233456[min_distance_index];
		
		
		//发送控制指令
		six_joint_to_targetAngle(target_theta123456,1,six_direction,joint_speed);
		
		return 0;
	}
	
}

//测试变量
uint16_t speed = Default_rotate_speed;
uint8_t Motor_Select = 0;
uint8_t cmd_type = 0;
float move = 0.0f;
float rotate = 0.0f;
float end_target[3]={131.6,0,202.5};
float usetime = 5;
/*
	主函数：其余指令都在该函数里面实现
*/
void usermain()
{
	uint8_t can_cmd_type = 0xff;      //控制指令
	float receive_theta_value[6];     //接收六个关节弧度数组
	uint8_t six_direction[6];           //接收六个轴的方向
	
	uint16_t erro_counts = 0;
	
	//先获得当前六个轴的角度值
	for(uint8_t i=0;i<Test_Motor_Num;i++)
	{
		CAN_Send_Motor(i+1,5,0,0,0);
		do
		{
			if(RxHeader.Identifier == 0x21+i)
				can_cmd_type = CanFD_Message.command_type;
			
			erro_counts++;
			if(erro_counts>2000)
			{	
				CAN_Send_Motor(i+1,5,0,0,0);
				erro_counts = 0;
			}
		}while(can_cmd_type!=5);
		receive_theta_value[i] = CanFD_Message.Control_Target*0.01745329f;  //将角度转换为弧度;
		six_direction[i] = CanFD_Message.direction;
		can_cmd_type = 0xff;
	}
	
	//控制指令实施
	uint8_t control_cmd = 0;                 //控制指令
	uint8_t joint_select = 0;                   //指定关节
	float control_angle[6];                     //关节控制角度数组
	uint16_t joint_speed = Default_rotate_speed;//关节旋转速度
	
	uint16_t erro_temp = 0;
	int ret = 0; 
	float Initial_Angle[6] = {0,90,0,0,0,0};   //各关节初始校准角度值，单位：度
	
	
	uint16_t cnt = 0;//点位记录变量
	uint8_t finish_flag = 0;
	
	// 初始化动力学模型
    Dynamics_Init(&arm_dynamics);
    printf("动力学模型初始化完成\r\n");
	
	for(;;) //无限循环
	{
		//指令接收
		while(joint_select<1 || joint_select>6) 
			joint_select = Motor_Select;
		joint_select = Motor_Select;
		control_cmd = cmd_type;
		cmd_type = 0;
		joint_speed = speed;
//		printf("测试\r\n");
		//状态机
		switch(control_cmd)
		{
			
			case 1:   //指定轴方向取反
				//方向取反
				if(six_direction[joint_select-1] == 0) six_direction[joint_select-1] = 1;
				else if(six_direction[joint_select-1] == 1) six_direction[joint_select-1] = 0;
				//控制指令发送
				CAN_Send_Motor(joint_select,1,0,six_direction[joint_select-1],0);
				break;
			case 2:   //指定关节旋转角度(相对原来的角度增量)
				//控制指令发送
				CAN_Send_Motor(joint_select,2,control_angle[0],six_direction[joint_select-1],joint_speed);
				break;
			case 3:   //设定某个轴的初始值(即设置轴的初始角度)
				//控制指令发送
				CAN_Send_Motor(joint_select,3,Initial_Angle[joint_select-1],six_direction[joint_select-1],0);
				break;
			case 4:   //指定某关节进行绝对角度旋转，相对于校准后的初始角度
				//控制指令发送
				CAN_Send_Motor(joint_select,4,control_angle[0],six_direction[joint_select-1],joint_speed);
				break;
			case 5:   //获取六个当前电机角度(输出轴的角度，算上减速器后的角度，加上初始化校准角度)	
				for(uint8_t i=0;i<Test_Motor_Num;i++)
				{
					CAN_Send_Motor(i+1,5,0,0,0);
					do
					{
						if(RxHeader.Identifier == 0x21+i)
							can_cmd_type = CanFD_Message.command_type;
					}while(can_cmd_type!=5);
						receive_theta_value[i] = CanFD_Message.Control_Target*0.01745329f;  //将角度转换为弧度;
						six_direction[i] = CanFD_Message.direction;
						can_cmd_type = 0xff;
				}
				break;
			case 6:   //六轴回归初始角度值
			{
				uint8_t finish_flag = 0;
				//发送初始角度控制值
				for(uint8_t i =0;i<Test_Motor_Num;i++)
				{   //绝对角度控制
					if(i==1)
						joint_speed = 3;
					else
						joint_speed = 3;
					CAN_Send_Motor(i+1,4,Initial_Angle[i],six_direction[i],joint_speed);
					
				}			
				do
				{
					finish_flag = 0; //当六轴都到达初始角度才跳出
					//获取六轴角度值，等待回到初始角度
					for(uint8_t i=0;i<Test_Motor_Num;i++)
					{
						CAN_Send_Motor(i+1,5,0,0,0);
						do
						{
							erro_counts++;
							if(RxHeader.Identifier == 0x21+i)
								can_cmd_type = CanFD_Message.command_type;
							if(erro_counts>2000) 
							{
								erro_counts = 0;
								CAN_Send_Motor(i+1,5,0,0,0);
							}
						}while(can_cmd_type!=5);
							receive_theta_value[i] = CanFD_Message.Control_Target*0.01745329f;  //将角度转换为弧度;
							six_direction[i] = CanFD_Message.direction;
							can_cmd_type = 0xff;
					
						//如果到达了初始角度
						if(fabs(receive_theta_value[i] - Initial_Angle[i]*0.01745329f)<0.1f)
							finish_flag++;
					}
				
			    }while(finish_flag!=Test_Motor_Num);
				break;
			}
			case 7:   //X方向移动
				move_rotate_cmd(1,move,0.0f,joint_speed);
				break;
			case 8:   //Y方向移动
				move_rotate_cmd(2,move,0.0f,joint_speed);
				break;
			case 9:   //Z方向移动
				move_rotate_cmd(3,move,0.0f,joint_speed);
				break;
			case 10:   //绕X轴旋转
				move_rotate_cmd(4,0.0f,rotate,joint_speed);
				break;
			case 11:   //绕Y轴旋转
				move_rotate_cmd(5,0.0f,rotate,joint_speed);
				break;
			case 12:   //绕Z轴旋转
				move_rotate_cmd(6,0.0f,rotate,joint_speed);
				break;
			case 13:  //六轴直线路径规划
				/*1、输入终点和总规划时间,得到六轴各点位的位置和速度信息*/
				ret = line_planning(end_target,usetime);
				if(ret!=0) 
				{
					printf("erro: %d",ret);
					break;
				}
				
				/*2、将获得的位置信息由-180~180转化为0~360，以便CAN发送*/
				for(uint8_t i=0;i<6;i++)                      //all_point_theta[path_point_nums][6]
				{                                             //path_six_speed[6][path_point_nums]
					for(uint8_t j=0;j<path_point_nums;j++)
					{
						//将角度限制在0-360度
						while(all_point_theta[j][i]>360.0f) all_point_theta[j][i] -= 360.0f;
						while(all_point_theta[j][i]<0.0f) all_point_theta[j][i] += 360.0f;
					}
				}
				
				/*3、六轴清零操作*/
				printf("六轴清零\r\n");
				for(uint8_t i=0;i<6;i++)
				{
					CAN_Send_Motor(i+1,6,0,0,0);   //发送指令6，清零
					//检查清零指令是否执行
					do
					{
						erro_counts++;
						if(erro_counts>2000)  //计次次数不能太小，不然会占用总线，影响接收
						{
							erro_counts = 0;
							CAN_Send_Motor(i+1,6,0,0,0);
						}
						if(RxHeader.Identifier == 0x21+i)
							can_cmd_type = CanFD_Message.command_type;
					}while(can_cmd_type!=6);
					can_cmd_type = 0xff;
				}
				
				/*4、发送六轴各个点位的位置和速度*/
				//发送坐标和速度给电机
				for(uint8_t i=0;i<6;i++)//电机六个轴
				{
					printf("第%d轴电机数据：",i+1);    //第i轴电机的位置速度信息
					for(uint8_t j=0;j<path_point_nums;j++)
					{	//发送第五轴的数据
						CAN_Send_Motor(i+1,7,all_point_theta[j][i],six_direction[i],path_six_speed[i][j]);
						
						while(erro_counts<2000)	erro_counts++; //避免一直进入该状态，连发导致接收出问题
						erro_counts = 0;
						
						//发送确保单片机接收
						CANFD_TxData[7] = j+1;
						CAN_Send_Motor(i+1,10,0,six_direction[i],j+1);
						do
						{
							erro_counts++;
							if(erro_counts>2000)
							{
								CANFD_TxData[7] = j+1;
								CAN_Send_Motor(i+1,10,0,six_direction[i],0);
								erro_counts = 0;
							}
							
							if(RxHeader.Identifier == 0x21+i)   
							{
								can_cmd_type = CanFD_Message.command_type;
								
									if(CANFD_RxData[7] == j)    //前面未接收到数据发送，重新发送
									{
										erro_temp ++;
										if(erro_temp>2000)
										{
											CAN_Send_Motor(i+1,7,all_point_theta[j][i],six_direction[i],path_six_speed[i][j]);
											erro_temp = 0;
										}
										
									}	
								CanFD_Message.command_type = 0;							
							}
							
							if(CANFD_RxData[7] != j+1)   //避免重复接收到指令10导致漏发路径点
								can_cmd_type = 0;
							
						}while(can_cmd_type!=10);
						
						can_cmd_type = 0xff;
						printf("%f ",all_point_theta[j][i]);
					}
					printf("\r\n");
				}
				
				printf("开始运动！！！\r\n");
				/*5、发送运动指令8*/
				for(uint8_t i=0;i<6;i++)
				{
					CAN_Send_Motor(i+1,8,0,0,one_time);
					do
					{
						erro_counts++;
						if(RxHeader.Identifier == 0x21+i)
							can_cmd_type = CanFD_Message.command_type;
						if(erro_counts>2000)
						{
							CAN_Send_Motor(i+1,8,0,0,one_time);	
							erro_counts = 0;
						}
							
					}while(can_cmd_type!=8);
					can_cmd_type = 0xff;
				}
				start_flag = 1;       //记录开始时间
				
				/*6、等待规划完成*/
				for(uint8_t i=0;i<6;i++)
				{
					CAN_Send_Motor(i+1,9,0,0,0);
					do
					{
						erro_counts++;
						if(RxHeader.Identifier == 0x21+i)
							can_cmd_type = CanFD_Message.command_type;
						if(erro_counts>2000)
						{
							CAN_Send_Motor(i+1,9,0,0,0);	
							erro_counts = 0;
						}
							
					}while(can_cmd_type!=9);
					can_cmd_type =0xff;
				}
				start_flag = 0;
				printf("轨迹规划用时:%d\r\n",time_sum/8);
				time_sum = 0;
				break;
			case 14: //设定六轴的初始值(即设置轴的初始角度)
				//控制指令发送
				for(uint8_t i=0;i<6;i++)
				{
					CAN_Send_Motor(i+1,3,Initial_Angle[i],six_direction[i],0);
					HAL_Delay(10);
				}	
				break;
			case 15:  //路径规划单轴调试
				//发送终点坐标和用时，得到在各点时的各轴速度和角度值
				ret = line_planning(end_target,usetime);
				if(ret!=0) 
				{
					printf("erro: %d",ret);
					break;
				}
				
				//将速度和位置发送给各轴
				for(uint8_t i=0;i<6;i++)                      //all_point_theta[path_point_nums][6]
				{                                             //path_six_speed[6][path_point_nums]
					for(uint8_t j=0;j<path_point_nums;j++)
					{
						//将角度限制在0-360度
						while(all_point_theta[j][i]>360.0f) all_point_theta[j][i] -= 360.0f;
						while(all_point_theta[j][i]<0.0f) all_point_theta[j][i] += 360.0f;
					}
				}
				
				//发送单轴运动
				printf("清零");
				//先清零操作
				CAN_Send_Motor(test_joint,6,0,0,0);   //发送指令6，清零
				//检查清零指令是否执行
				do
				{
					erro_counts++;
					if(erro_counts>3000)  //计次次数不能太小，不然会占用总线，影响接收
					{
						erro_counts = 0;
						CAN_Send_Motor(test_joint,6,0,0,0);
					}
					if(RxHeader.Identifier == 0x21+test_joint-1)
					can_cmd_type = CanFD_Message.command_type;
				}while(can_cmd_type!=6);
				
			
				printf("\r\n单轴测试值:");
				
				
				//发送坐标和速度给电机
				for(uint8_t i=0;i<path_point_nums;i++)
				{	//发送第五轴的数据
					CAN_Send_Motor(test_joint,7,all_point_theta[i][test_joint-1],six_direction[test_joint-1],path_six_speed[test_joint-1][i]);
					
					while(erro_counts<2000)	erro_counts++; //避免一直进入该状态，连发导致接收出问题
					erro_counts = 0;

					
					//发送确保单片机接收
					CANFD_TxData[7] = i+1;
					CAN_Send_Motor(test_joint,10,0,six_direction[test_joint-1],i+1);
					do
					{
						erro_counts++;
						if(erro_counts>2000)
						{
							CANFD_TxData[7] = i+1;
							CAN_Send_Motor(test_joint,10,0,six_direction[test_joint-1],0);
							erro_counts = 0;
						}
						if(RxHeader.Identifier == 0x21+test_joint-1)
						{
							can_cmd_type = CanFD_Message.command_type;
							
								if(CANFD_RxData[7] == i)
								{
									erro_temp ++;
									if(erro_temp>2000)
									{
										CAN_Send_Motor(test_joint,7,all_point_theta[i][test_joint-1],six_direction[test_joint-1],path_six_speed[test_joint-1][i]);
										erro_temp = 0;
									}
									
								}	
							
	
							CanFD_Message.command_type = 0;							
						}		
						if(CANFD_RxData[7] != i+1)
							can_cmd_type = 0;
					}while(can_cmd_type!=10);
					can_cmd_type = 0xff;
					printf("%f ",all_point_theta[i][test_joint-1]);
				}
				
				printf("\r\n");
				//发送运动指令
				CAN_Send_Motor(test_joint,8,0,0,one_time);
				start_flag = 1;
				do
				{
					erro_counts++;
					if(RxHeader.Identifier == 0x21+test_joint-1)
						can_cmd_type = CanFD_Message.command_type;
					if(erro_counts>2000)
					{
						CAN_Send_Motor(test_joint,8,0,0,one_time);	
						erro_counts = 0;
					}
						
				}while(can_cmd_type!=8);
				can_cmd_type = 0xff;
				
				//等待规划完成
				do
				{
					erro_counts++;
					if(RxHeader.Identifier == 0x21+test_joint-1)
						can_cmd_type = CanFD_Message.command_type;
					if(erro_counts>2000)
					{
						CAN_Send_Motor(test_joint,9,0,0,0);	
						erro_counts = 0;
					}
						
				}while(can_cmd_type!=9);
				start_flag = 0;
				can_cmd_type =0xff;
				printf("轨迹规划用时:%d\r\n",time_sum/8);
				time_sum = 0;
				break;
			case 16:   //使能重力补偿
				gravity_comp_enabled = 1;
				CAN_Send_Motor(2,12,0,0,0);
				printf("重力补偿已使能\r\n");
				break;
			case 17:   //禁用重力补偿
				gravity_comp_enabled = 0;
				CAN_Send_Motor(2,13,0,0,0);
				printf("重力补偿已禁用\r\n");
				break;
			case 18:  //ROS控制模式启用
				rosserial_enabled = 1;
				printf("ROS控制模式已启用\r\n");
				break;
			case 19:  //ROS控制模式禁用
				rosserial_enabled = 0;
				receive_ros_cnt = 0;
				printf("ROS控制模式已禁用\r\n");
				break;
		}
		control_cmd = 0;
		
		//ROS控制模式
		if(rosserial_enabled)
		{	
			if(ros_command_received==0)
				Command_GetCommand();
			
		    // 检查是否收到ROS命令
			if (ros_command_received)
			{
				// 处理ROS命令
	    	    process_ros_command(ros_command);
				
				// 清除标志
				ros_command_received = 0;
				
				// 清空命令缓冲区
				memset(ros_command, 0, sizeof(ros_command));
			} 
			//判断接收是否完全
			if(receive_ros_cnt == receive_ros_sum)
			{
				//下面直接copy了control_cmd==13的控制指令
				
				/*3、六轴清零操作*/
				printf("六轴清零\r\n");
				for(uint8_t i=0;i<6;i++)
				{
					CAN_Send_Motor(i+1,6,0,0,0);   //发送指令6，清零
					//检查清零指令是否执行
					do
					{
						erro_counts++;
						if(erro_counts>2000)  //计次次数不能太小，不然会占用总线，影响接收
						{
							erro_counts = 0;
							CAN_Send_Motor(i+1,6,0,0,0);
						}
						if(RxHeader.Identifier == 0x21+i)
							can_cmd_type = CanFD_Message.command_type;
					}while(can_cmd_type!=6);
					can_cmd_type = 0xff;
				}
				
				/*4、发送六轴各个点位的位置和速度*/
				//发送坐标和速度给电机
				for(uint8_t i=0;i<6;i++)//电机六个轴
				{
					printf("第%d轴电机数据：",i+1);    //第i轴电机的位置速度信息
					for(uint8_t j=0;j<receive_ros_cnt-1;j++)   
					{	//发送第五轴的数据
						CAN_Send_Motor(i+1,7,all_point_theta[j][i],six_direction[i],path_six_speed[i][j]);
						
						while(erro_counts<2000)	erro_counts++; //避免一直进入该状态，连发导致接收出问题
						erro_counts = 0;
						
						//发送确保单片机接收
						CANFD_TxData[7] = j+1;
						CAN_Send_Motor(i+1,10,0,six_direction[i],all_point_time[j]);
						do
						{
							erro_counts++;
							if(erro_counts>2000)
							{
								CANFD_TxData[7] = j+1;
								CAN_Send_Motor(i+1,10,0,six_direction[i],all_point_time[j]);
								erro_counts = 0;
							}
							
							if(RxHeader.Identifier == 0x21+i)   
							{
								can_cmd_type = CanFD_Message.command_type;
								
									if(CANFD_RxData[7] == j)    //前面未接收到数据发送，重新发送
									{
										erro_temp ++;
										if(erro_temp>2000)
										{
											CAN_Send_Motor(i+1,7,all_point_theta[j][i],six_direction[i],path_six_speed[i][j]);
											erro_temp = 0;
										}
										
									}	
								CanFD_Message.command_type = 0;							
							}
							
							if(CANFD_RxData[7] != j+1)   //避免重复接收到指令10导致漏发路径点
								can_cmd_type = 0;
							
						}while(can_cmd_type!=10);
						
						can_cmd_type = 0xff;
						printf("%f ",all_point_theta[j][i]);
					}
					printf("\r\n");
				}
				
				printf("开始运动！！！\r\n");
				/*5、发送运动指令8*/
				for(uint8_t i=0;i<6;i++)
				{
					CAN_Send_Motor(i+1,8,0,0,200);    //取消发送固定时间，此处时间无意义，只是留着不修改
					do
					{
						erro_counts++;
						if(RxHeader.Identifier == 0x21+i)
							can_cmd_type = CanFD_Message.command_type;
						if(erro_counts>2000)
						{
							CAN_Send_Motor(i+1,8,0,0,200);	
							erro_counts = 0;
						}
							
					}while(can_cmd_type!=8);
					can_cmd_type = 0xff;
				}
				start_flag = 1;       //记录开始时间
				
				/*6、等待规划完成*/
				for(uint8_t i=0;i<6;i++)
				{
					CAN_Send_Motor(i+1,9,0,0,0);
					do
					{
						erro_counts++;
						if(RxHeader.Identifier == 0x21+i)
							can_cmd_type = CanFD_Message.command_type;
						if(erro_counts>2000)
						{
							CAN_Send_Motor(i+1,9,0,0,0);	
							erro_counts = 0;
						}
							
					}while(can_cmd_type!=9);
					can_cmd_type =0xff;
				}
				start_flag = 0;
				printf("轨迹规划用时:%d\r\n",time_sum/8);
				time_sum = 0;
				receive_ros_cnt = 0;
				
			
			}
		
		}
		
		//重力补偿模式
		if(gravity_comp_enabled)
		{
			//获取六个当前电机角度(输出轴的角度，算上减速器后的角度，加上初始化校准角度)	
			for(uint8_t i=0;i<Test_Motor_Num;i++)
			{
				CAN_Send_Motor(i+1,5,0,0,0);
				do
				{
					if(RxHeader.Identifier == 0x21+i)
						can_cmd_type = CanFD_Message.command_type;
				}while(can_cmd_type!=5);
					receive_theta_value[i] = CanFD_Message.Control_Target*0.01745329f;  //将角度转换为弧度;
					six_direction[i] = CanFD_Message.direction;
					can_cmd_type = 0xff;
			}
			
			//计算重力补偿力矩
			Simple_Gravity_Compensation(receive_theta_value,gravity_torques);
			
			//发送给电机端,先测试电机2补偿电流，扭矩常数3.46
			gravity_torques[1] = gravity_torques[1] / 3.46f;
			if(gravity_torques[1]>0.45f)
				gravity_torques[1] = 0.45f;
			if(gravity_torques[1]<-0.45f)
				gravity_torques[1] = -0.45f;
			
			printf("关节2重力补偿: θ=%.1f°,I=%.3fA\r\n", receive_theta_value[1] * 57.3f, gravity_torques[1]);
			
			//通过CAN发送补偿电流
			CAN_Send_Motor(2,12,gravity_torques[1],0,0);
			
		}
		
		
		
		
		
		
	}
}
