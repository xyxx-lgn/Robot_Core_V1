#include "rosserial.h"


/* === 环形缓冲区相关定义 === */
//指令最小长度
#define CMD_MIN_LENTH  20  //不确定指令长度，但是应该不超过40     
//环形缓冲区大小
#define CIRCLE_BUFFER_SIZE 200   
//循环缓冲区
uint8_t circle_buffer[CIRCLE_BUFFER_SIZE];
//循环缓冲区读索引(若环形缓冲区大于256，需要更改类型)
volatile uint8_t read_index = 0;
//环形缓冲区写索引
volatile uint8_t write_index = 0;




/* === ROS串口通信相关全局变量 === */
char ros_command[200];             // 存储ROS命令
volatile uint8_t ros_command_received = 0;  // 命令接收标志
int receive_ros_cnt = 0;           //接收计次变量，用于查看接受次数
int receive_ros_sum = 199;           //接收点的总数个数
float recive_ros_time[2]={0};      //ros接收指令时间，recive_ros_time[1]为上一次时间，recive_ros_time[0]为此次时间


//存储所有路径点角度解数组
extern float all_point_theta[MAX_POINT_NUMS][6];
//各轴输出轴的速度存储
extern uint16_t path_six_speed[6][MAX_POINT_NUMS]; //单位：转/分
//速度限幅值
extern uint16_t six_joint_max_speed[6];
//各点运动运动间隔时间存储
extern uint16_t all_point_time[MAX_POINT_NUMS]; //单位: 毫秒


/*
	功能:增加读索引的值
	参数:uint8_t lenth  要增加的长度
*/
void Command_AddReadIndex(uint8_t lenth)
{
	read_index += lenth;
	read_index %= CIRCLE_BUFFER_SIZE;   //若增加后的值大于环形缓冲区最大值，就继续接着从前面开始，避免值超出限制
}

/*
	功能:读取第i位的数据，若超过环形缓冲区最大长度则循环处理
	参数:uint16_t i,读取的位数下标
*/
uint8_t Command_Read(uint16_t i)
{
	uint8_t index = i%CIRCLE_BUFFER_SIZE;
	return circle_buffer[index];
}

 
/*
	功能:计算未被处理的数据长度
*/
//uint8_t Command_GetLenth()
//{
//	//当读取索引值一致的时候，认为缓冲区未处理的数据为空
//	if(read_index == write_index)
//		return 0;
//	
//	//如果环形缓冲区已满，返回CIRCLE_BUFFER_SIZE(为了避免无法分清楚是否缓冲区已满或者为空，因此其实当缓冲区满了时，读写指针间还有一个空间)
//	if(read_index == write_index+1  || (write_index == CIRCLE_BUFFER_SIZE-1 && read_index == 0))
//		return CIRCLE_BUFFER_SIZE - 1;
//	
//	//如果环形缓冲区未满
//	if(read_index<=write_index)
//		return write_index - read_index;
//	else
//		return CIRCLE_BUFFER_SIZE - read_index + write_index;
//}
/*
或者上面这代码可以写成
*/
uint8_t Command_GetLenth()
{
		return (write_index + CIRCLE_BUFFER_SIZE - read_index)%CIRCLE_BUFFER_SIZE;
}




/*
	功能:计算环形缓冲区未被写入数据的空余部分
*/
uint8_t Command_GetHave()
{
	return CIRCLE_BUFFER_SIZE - 1 - Command_GetLenth();
}


/*
	功能:向环形缓冲区写入数据
	参数:uint8_t* data  接收到的数组首地址
		 uint8_t lenth  接收到的数据长度
	返回值:数据长度
*/
uint8_t Command_Write(uint8_t* data,uint8_t lenth)
{
	//零长度时直接返回
	if(lenth == 0) return 0;
	
	//如果当前缓存区的区域不够写入数据时，则不写入数据，此时返回错误0
	if(Command_GetHave()<lenth)
		return 0;
	
	//当此时空间足够时
	//此时环形缓冲区后面空间足够，不用把数据截成两段时
	if(write_index+lenth<CIRCLE_BUFFER_SIZE)
	{
		memcpy(circle_buffer+write_index,data,lenth);
		write_index += lenth;
	}
	else
	{
		uint8_t first_lenth = CIRCLE_BUFFER_SIZE - write_index;
		memcpy(circle_buffer+write_index,data,first_lenth);
		memcpy(circle_buffer,data+first_lenth,lenth-first_lenth);
		write_index = lenth - first_lenth;
	}
	return lenth;
}


/*
	功能:解析环形缓冲区得到指令
	返回值:1表示数据成功解析，0表示错误
*/
uint8_t Command_GetCommand()
{
	uint8_t use_lenth = 0;      //被写入的长度
	uint8_t frame_lenth = 0;    //数据包长度
	uint8_t underscore_cnt;     //检查数据格式里面的下划线数目
	
	//如果目前我的指令正在解析,0为上一条指令解析完成
	if(ros_command_received == 1) 
		return 0;
		
	while(1)
	{
		use_lenth = Command_GetLenth();
		//如果此时环形缓冲区内被写入的长度小于最小指令长度，则不可能有有效指令
		if(use_lenth<CMD_MIN_LENTH)
			return 0;
		
		//判断是不是包头,往后检查
		if(Command_Read(read_index) != 'J')  
		{
			Command_AddReadIndex(1);  //往后读取，read_index+=1
			continue;
		}
		
		frame_lenth = 0;
		
		//结尾检查,没检测到结尾_E直接重新接收指令退出
		for(uint8_t i=1;i<use_lenth;i++)
		{ 
			//避免read_index+i>255
			if(Command_Read((uint16_t)(read_index+i))=='E')   
			{
				frame_lenth = i+1;
				break;
			}
		}
		
		// 如果没找到帧尾E
		if(frame_lenth == 0)
		{
			//如果快找完了还没遇到结尾E则跳出
			if(use_lenth >= (CIRCLE_BUFFER_SIZE - 2))
			{
				Command_AddReadIndex(1);
			}
			return 0; 
		}
		
		//接收数据指令
		for(uint8_t i=0;i<frame_lenth;i++)
		{
			ros_command[i] = (char)Command_Read((uint16_t)(read_index+i));
		}
		ros_command[frame_lenth] = '\0';
		
		//更新read_index;
		Command_AddReadIndex(frame_lenth);
		
		//校验一下数据格式是否正确，J_%d_%d_%f_%f_%f_%f_%f_%f_%f_E 共有10个下划线
		underscore_cnt = 0;
		for(uint8_t i=0;i<frame_lenth;i++)
		{
			if (ros_command[i] == '_') 
				underscore_cnt++;
		}
		if(ros_command[0] == 'J' && ros_command[frame_lenth - 1] == 'E' && underscore_cnt == 10)
		{
			ros_command_received = 1;
			return 1;
		}
	}
}



/* === ROS命令处理函数（得到一个完整数据进行解析） === */
void process_ros_command(char* command) 
{
//    char response[100];    //接收信息并打印发给ROS端查看
	static int now_index = 0;
	static float begin_angle[6] = {0,0,0,0,0,0};   //记录起始角度
    
    // 1. 初始化命令: INIT
    if (strcmp(command, "INIT\n") == 0) 
	{
//        HAL_UART_Transmit(&huart2, (uint8_t*)response, strlen(response), 100);
    }
    
    // 2. 关节角度命令: J_角度1_角度2_角度3_角度4_角度5_角度6_E
    else if (strncmp(command, "J_", 2) == 0) 
	{
        float angles[6] = {0};
        
        // 解析命令： 当前点的下标(从1开始) 点的总数 发送的时间（单位：秒） 6个角度（单位：度）
       int n = sscanf(command, "J_%d_%d_%f_%f_%f_%f_%f_%f_%f_E", 
			   &now_index,&receive_ros_sum,&recive_ros_time[0],
               &angles[0], &angles[1], &angles[2],
               &angles[3], &angles[4], &angles[5]);
	   
	   if(n!=9) return;
	   
	   //保护receive_ros_cnt，如果超出最大点数值，则此次规划无效
	   if (receive_ros_cnt >= (MAX_POINT_NUMS + 1))
		   return; 
	   receive_ros_cnt++;
        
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
		if(time_diff<0.001) time_diff = 0.001;
		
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

			//接收时间间隔值对于每个轴来说，相同的时间间隔都一致，因此每个点只接收一次。单位:ms
			all_point_time[receive_ros_cnt-2] = (uint16_t)(time_diff*1000);  //先乘以1000在强转，不然小于1s全为0	
			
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

