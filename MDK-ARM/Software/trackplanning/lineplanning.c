#include "lineplanning.h"
#include "Kinematics.h"
#include "usermain.h"
#include "My_Can.h"

extern CANFD_Message CanFD_Message;     //CAN消息结构体
extern Six_Planning_Speed six_planning; //六轴直线规划结构体

#define Six_Speed_Line   300

//输出轴速度限制，单位：rad/s   7.8539816，2.9088820，2.9088820，10.4719755，10.4719755，10.4719755
//static uint16_t six_joint_max_speed[6] = {75,28,28,100,100,100};   //六轴直线规划输出轴速度，单位：转/分
uint16_t six_joint_max_speed[6] = {(Six_Speed_Line*6)/8,(Six_Speed_Line*6)/36,(Six_Speed_Line*6)/36,(Six_Speed_Line*6)/10,(Six_Speed_Line*6)/10,(Six_Speed_Line*6)/10};   //六轴直线规划输出轴速度，单位：转/分


//路径点的个数
int path_point_nums = 0;
//存储所有路径点角度解数组
float all_point_theta[MAX_POINT_NUMS][6];
//各轴输出轴的速度存储
uint16_t path_six_speed[6][MAX_POINT_NUMS]; //单位：转/分
//各轴运动运动间隔时间存储
uint16_t all_point_time[6][MAX_POINT_NUMS]; //单位: 毫秒
//单个时间间隔
uint16_t one_time = 0;


/*
函数功能：
	直线路径规划
参数：
	float* end_position:   直线规划末端坐标值，包含XYZ值
	float usetime:     直线规划用时，单位：s

	
*/
int line_planning(float* end_position,float usetime)
{
	//判断终点坐标是否合法
	if(judge_position_legality(end_position)!=0) return -1;    //终点位置不合法
	
	//得到起始位姿信息
	uint8_t can_type = 0xff;          //can接收指令,用于判断是否成功接收
	float receive_theta_value[6];     //接收六个关节弧度数组
	uint8_t six_direction[6];        //接收六轴方向信息
	float start_pose[3][3];          //最终变换矩阵的姿态
	float start_position[3];         //终变换矩阵的位置
	
	uint16_t erro_counts = 0;
	
	//先读取6个电机的弧度
	for(uint8_t i =0;i<6;i++)
	{
		CAN_Send_Motor(i+1,5,0,0,0);    //发送指令5，电机接收到后发送当前电机角度
		
		do
		{
			if(RxHeader.Identifier == 0x21+i)
				can_type = CanFD_Message.command_type;
			erro_counts++;
			if(erro_counts>2000)
			{
				erro_counts = 0;
				CAN_Send_Motor(i+1,5,0,0,0);
			}
			
		}while(can_type != 5);          //判断是否接收到，若接收到指令1，则成功接收                                                          
		receive_theta_value[i] = CanFD_Message.Control_Target*0.01745329f;  //将角度转换为弧度;
		six_direction[i] = CanFD_Message.direction;
		can_type = 0xff;
	}
	
	//运用正运动学获得当前角度下的位姿
	forward_calculate_pose_position(receive_theta_value,start_pose,start_position);
	
	//(打印信息)
	printf("Start_Pose: \r\n");
	for(uint8_t i=0;i<3;i++)
	{
		for(uint8_t j=0;j<3;j++)
		{
			printf("%f ",start_pose[i][j]);
		}
		printf("\r\n");	
	}
	printf("\r\nStart_Position: \r\n");
	for(uint8_t i=0;i<3;i++)
		printf("%f ",start_position[i]);
	printf("\r\n起始角度:\r\n");
	for(uint8_t i=0;i<6;i++)
		printf("%f ",receive_theta_value[i]*57.2957795f);
	printf("\r\n");
	
	//计算轨迹长度
	float total_lenth = sqrt(pow(end_position[0]-start_position[0],2)+pow(end_position[1]-start_position[1],2)+pow(end_position[2]-start_position[2],2));
	
	if(total_lenth>MAX_PATH_LENTH)   
		return -2; //规划路径长度大于最大长度
	else if(total_lenth<POINT_PATH_GAP)
		return -3; //规划路径长度小于最小规划点间隔
	
	//如果轨迹长度合法，来计算轨迹点个数
	
	path_point_nums = (int)(total_lenth/POINT_PATH_GAP);
	if(total_lenth-path_point_nums*POINT_PATH_GAP>0.01f)
		path_point_nums++;    //如果轨迹终点在最小间隔中间则加上一个轨迹点
	
	//检测轨迹规划速度是否大于最大设定速度，如果大于，则按照最大规划速度来运行
	if(total_lenth/usetime>MAX_PATH_SPEED)
	{
		usetime = total_lenth / MAX_PATH_SPEED;
		printf("总规划速度过大，新的总规划时间为:%f\r\n",usetime);
	}
	
	//XYZ轨迹自增间隔
	float XYZ_One_Gap[3];
	XYZ_One_Gap[0] = (end_position[0] - start_position[0])/total_lenth;
	XYZ_One_Gap[1] = (end_position[1] - start_position[1])/total_lenth;
	XYZ_One_Gap[2] = (end_position[2] - start_position[2])/total_lenth;
	
	//存储上一次所有轴角度，用于后续筛选最优解存储
	float last_theta[6];
	memcpy(last_theta,receive_theta_value,6*sizeof(float));
	
	for(uint8_t i=1;i<=path_point_nums;i++)  //计算并存储所有解，除起点外
	{
		float position[3];   //所有路径点的位置
		if(i==path_point_nums)  //最后一个路径点
		{
			position[0] = end_position[0];
			position[1] = end_position[1];
			position[2] = end_position[2];
		}
		else
		{
			position[0] = start_position[0] + POINT_PATH_GAP * i * XYZ_One_Gap[0];
			position[1] = start_position[1] + POINT_PATH_GAP * i * XYZ_One_Gap[1];
			position[2] = start_position[2] + POINT_PATH_GAP * i * XYZ_One_Gap[2];
		}
		
		//逆运动学求解角度
		int result_nums = 0;        //求的的解个数
		float theta123456[8][6];    //求解的六轴弧度值
		
		//求解出六轴角度值
		inv_calculate_theta123456(position,start_pose,&result_nums,theta123456);
		
		//判断解是否合法
		int legality_nums = 0;                //合法的解的数量
		float legality_theta1233456[8][6];    //合法的六轴弧度值
		
		//判断角度是否合法,(是否在轴可到达范围)
		for(uint8_t j =0;j<result_nums;j++)
		{
			if(judge_theta_legality(theta123456[j])==0)  //如果当前角度值合法
			{
				memcpy(legality_theta1233456[legality_nums],theta123456[j],6*sizeof(float));
				legality_nums++;
			}
		}
		
		//检查是否存在一组合法解
		if(legality_nums == 0)
			return -4;    //表示所有解都不合法，路径点上存在一个点位无解
		else  ////若存在一组解以上则判断哪组解运动距离最短
		{
			float min_distance = calculate_min_distance(legality_theta1233456[0],last_theta);
			float temp_distance;
			int min_distance_index = 0;
			
			for(uint8_t j=1;j<legality_nums;j++)
			{
				temp_distance = calculate_min_distance(legality_theta1233456[j],last_theta);
				if(min_distance>temp_distance)
				{
					min_distance = temp_distance;
					min_distance_index = j;
				}
			}
			
			memcpy(last_theta,legality_theta1233456[min_distance_index],6*sizeof(float));           //将本次最优解记录下来
			for(uint8_t j=0;j<6;j++)
				legality_theta1233456[min_distance_index][j] *= 57.2957795f;                        //将弧度换成角度存储  
			memcpy(all_point_theta[i-1],legality_theta1233456[min_distance_index],6*sizeof(float)); //存储路径点位解
			printf("第%d组解角度值:",i);
			for(uint8_t k=0;k<6;k++)
				printf("%f ",all_point_theta[i-1][k]);
			printf("\r\n");
		}
	}	
	printf("\r\n");
	
	//存储完所有解后
	//将输入的时间换成单个时间间隔的时间，单位：ms
	float time_diff = (POINT_PATH_GAP/total_lenth)*usetime*1000;
	uint16_t one_time_gap = 0;
	
	if(time_diff<1)	one_time_gap = 1;
	else one_time_gap = (uint16_t)time_diff;
	
	usetime = one_time_gap * path_point_nums;   //将时间换成毫秒,为整数
	
	one_time =  one_time_gap;
	
	float joint_speed_temp = 0;
	
	//计算各轴速度
	for(uint8_t i=0;i<6;i++)
	{
		for(uint8_t j=0;j<path_point_nums;j++)
		{
			if(j==0)
			{
				joint_speed_temp = ((all_point_theta[0][i] - receive_theta_value[i]*57.2957795f)*1000)/(one_time_gap);
			}	
			else
			{
				joint_speed_temp = ((all_point_theta[j][i] - all_point_theta[j-1][i])*1000)/(one_time_gap);
			}
				
//			speed_temp = (int)(joint_speed_temp/1);
//			if(fabs(joint_speed_temp-speed_temp)>0.01)
//				speed_temp++;
//			if(speed_temp<0)
//				speed_temp = -speed_temp;
//			path_six_speed[i][j] = speed_temp;
			if(joint_speed_temp<0)
				joint_speed_temp = -joint_speed_temp;
			
			if(joint_speed_temp>(int)joint_speed_temp+0.05)
				path_six_speed[i][j] = joint_speed_temp+1;
			else
				path_six_speed[i][j] = joint_speed_temp;
			
			if(path_six_speed[i][j]>six_joint_max_speed[i])
				path_six_speed[i][j] = six_joint_max_speed[i];
				
		}
		
	}
	
	for(uint8_t i=0;i<6;i++)
	{
		printf("第%d轴速度值有:",i+1);
		for(uint8_t j=0;j<path_point_nums;j++)
			printf("%d ",path_six_speed[i][j]);
		printf("\r\n");
	}
	printf("\r\n");
	
	return 0;
}

