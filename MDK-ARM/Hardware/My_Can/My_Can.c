#include "My_Can.h"
#include "fdcan.h"

FDCAN_TxHeaderTypeDef TxHeader;
FDCAN_RxHeaderTypeDef RxHeader;
FDCAN_FilterTypeDef sFilter;
uint8_t CANFD_TxData[8];
uint8_t CANFD_RxData[8];
uint8_t Motor_Can_ID[6]={0x11,0x12,0x13,0x14,0x15,0x16};

extern CANFD_Message CanFD_Message;     //CAN消息结构体

uint16_t IDD;

void CANFD_Init_Config(void)  //过滤器，允许0x10-0x1F进入
{
	//过滤器配置,一共有14个过滤器，根据需求开启
    /* ---------- 过滤器 0： ---------- */
    sFilter.IdType       = FDCAN_STANDARD_ID;         //使用标准帧
    sFilter.FilterIndex  = 0;                         // 第 0 个过滤器
    sFilter.FilterType   = FDCAN_FILTER_MASK;         // 掩码模式
    sFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;   // 放进 FIFO0
    sFilter.FilterID1    = 0x020;                      // 期望 ID  0x0F    000 0010 0000
    sFilter.FilterID2    = 0x07F0;                      // 掩码：           111 1111 0000
                                                      //掩码1对应的位置意味着要比对一致的，0代表通过
    /* ---------- 过滤器 1： ---------- */
//    sFilter.IdType       = FDCAN_STANDARD_ID;         //使用标准帧
//    sFilter.FilterIndex  = 1;                         // 第 1 个过滤器
//    sFilter.FilterType   = FDCAN_FILTER_MASK;         // 掩码模式
//    sFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;   // 放进 FIFO0
//    sFilter.FilterID1    = 0x00F;                      // 期望 ID    
//    sFilter.FilterID2    = 0x7FF;                      // 掩码：

	
	/*
		注意：要使得过滤器生效一定要配置完过滤器和全局过滤器，缺失一个都没用
		HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilter);                //配置过滤器
		HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,                     //配置全局过滤器
							     FDCAN_REJECT,              // 拒绝不匹配的ID
                                 FDCAN_REJECT,              // 拒绝不匹配的ID
                                 FDCAN_FILTER_REJECT,       //拒绝所有标准远程帧(遥控帧)，
                                 FDCAN_FILTER_REJECT);      ////拒绝所有扩展远程帧(遥控帧)
	*/
	
	//接收0x2x的ID信息
    HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilter);                //配置过滤器
	
	/*
	第二三个参数取值：
		ID帧不匹配任何已配置过滤器时的处理方式：
		FDCAN_REJECT：拒绝接收
		FDCAN_ACCEPT_IN_RX_FIFO0：接受并存入RX FIFO0
		FDCAN_ACCEPT_IN_RX_FIFO1：接受并存入RX FIFO1
	第四五个参数取值：
		FDCAN_FILTER_REMOTE：不过滤，可被正常接收
		FDCAN_FILTER_REJECT：拒绝远程帧
	*/
	//配置全局过滤器
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, 
							     FDCAN_REJECT,              // 拒绝不匹配的ID
                                 FDCAN_REJECT,              // 拒绝不匹配的ID
                                 FDCAN_FILTER_REJECT,       //拒绝所有标准远程帧(遥控帧)，
                                 FDCAN_FILTER_REJECT);      ////拒绝所有扩展远程帧(遥控帧)

    /* 使能 FIFO0 新消息中断 */
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	
	//开启CAN
	HAL_FDCAN_Start(&hfdcan1);
}

/********************
CANFD数据发送：
	目前是经典CAN
	参数：ID，指令类型，目标值，方向
********************/
uint8_t CANFD_Send(uint8_t motor_id,uint8_t command_type,uint32_t target_value,uint8_t direction,uint16_t rotate_speed)
{
	//配置发送信息
	TxHeader.Identifier = motor_id;                        //设置标准帧ID为电机ID,0-7FF,这里是8位数据，取0-FF够用了
	TxHeader.IdType = FDCAN_STANDARD_ID;				   //使用标准帧
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;               //数据帧
	TxHeader.DataLength = FDCAN_DLC_BYTES_8;               //数据长度为8字节
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;       //主动错误状态
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;                //不启用比特率切换
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN;                 //经典CAN格式
	TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;      //不存储发送事件到事件FIFIO,默认不存储
	TxHeader.MessageMarker = 0x52;                         //消息标记,默认任意给值
	//TxHeader.TxEventFifoControl如果开启，会在发送中断里面将本帧时间戳等写入Tx Event FIFO，默认不存储
	//如果开启TxEventFifoControl，那么MessageMarker才有用，只是定义一个标签随意给值，方便让你知道是哪个有问题
	
	
	//发送数据填入
	CANFD_TxData[0] = command_type;                           //指令类型
	CANFD_TxData[1] = (target_value>>16)&0xFF;                //目标位置高字节  //目前只用了24位数据，有需要可以继续移位到32位
	CANFD_TxData[2] = (target_value>>8)&0xFF;                 //目标位置中字节 
	CANFD_TxData[3] = target_value&0xFF;                      //目标位置低字节
	CANFD_TxData[4] = direction;                          	  //方向
	CANFD_TxData[5] = (rotate_speed>>8)&0xFF;                 //预留高字节
	CANFD_TxData[6] = rotate_speed&0xFF;                      //预留低字节
	//CANFD_TxData[7] = 0x00;                                //轨迹规划的轨迹点数
	
	//发送数据
	if(HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,&TxHeader,CANFD_TxData)!=HAL_OK) return 1;
	return 0;
}

/********************
CANFD发送处理：
********************/
void CAN_Send_Motor(uint8_t Motor_ID,uint8_t command_type,float Control_Target,uint8_t direction,uint16_t Motor_Speed)
{
	uint32_t target_value = 0;       //目标位置
	uint16_t speed = 0;              //电机轴的速度
	if(Control_Target<0)   //方向，角度值处理
	{
		Control_Target = fabsf(Control_Target); //取绝对值
		if(direction == 0) direction = 1;
		else direction =0;
	}
	
	if(Motor_ID == 1)//GIM8108-8
	{	//下面的计算里面8.0f为电机减速比
		target_value = (uint32_t)((Control_Target * 8.0f * 16384.0f) / 360.0f);
		speed = Motor_Speed * 8;
//		if(speed > 600) speed = 600;
		CANFD_Send(0x11,command_type,target_value,direction,speed);
	}
	else if(Motor_ID == 2 || Motor_ID == 3)//GIM4310-36
	{	//下面的计算里面36.0f为电机减速比
		target_value = (uint32_t)((Control_Target * 36.0f * 16384.0f) / 360.0f);
		speed = Motor_Speed * 36;
//		if(speed > 1000) speed = 1000;
		if(Motor_ID == 2)
			CANFD_Send(0x12,command_type,target_value,direction,speed);
		else
			CANFD_Send(0x13,command_type,target_value,direction,speed);
	}
	else if(Motor_ID == 4 || Motor_ID == 5 || Motor_ID == 6)
	{	//下面的计算里面10.0f为电机减速比
		target_value = (uint32_t)((Control_Target * 10.0f * 16384.0f) / 360.0f);
		speed = Motor_Speed * 10;
//		if(speed > 10000) speed = 10000;
		if(Motor_ID == 4)
			CANFD_Send(0x14,command_type,target_value,direction,speed);
		else if(Motor_ID == 5)
			CANFD_Send(0x15,command_type,target_value,direction,speed);
		else
			CANFD_Send(0x16,command_type,target_value,direction,speed);
	}
}

/********************
CANFD数据接收：
	目前是经典CAN
********************/
void CANFD_ReceiveDate(uint8_t * recbuf,uint16_t Identifier,uint16_t len)
{
	//接收数据定义
	uint8_t command_type = 0;        //指令类型
	uint32_t target_value = 0;       //目标位置
	uint8_t direction = 0;           //方向
	float Control_Target = 0;        //目标位置(带方向)
	uint16_t rotate_speed = 0;       //旋转速度
	
	//检查数据长度
	if(len!=8) return ;
	
	//解析数据
	command_type = recbuf[0];
	target_value = (recbuf[1]<<16)|(recbuf[2]<<8)|recbuf[3];
	direction = recbuf[4];
	rotate_speed = (recbuf[5]<<8)|recbuf[6];

	//方向处理
	if(direction==0) Control_Target = target_value;
	else if(direction==1) Control_Target = (-1.0f)*target_value;
	
	//将此编码器数值大小转化为设定角度值
//	Control_Target = Control_Target*0.002197265625f;  //(Control_Target*360.0f)/(16384.0f*10.0f) 
	/*
	0.00274658f = 360.0f/(16384.0f*8.0f)   //8减速比
	0.00061035f = 360.0f/(16384.0f*36.0f)  //36减速比
	0.00219726f = 360.0f/(16384.0f*10.0f)	//10减速比	  	
	*/
	
	CanFD_Message.CAN_ID = Identifier;
	//根据电机ID和指令类型处理数据
	switch(Identifier)
	{
		case 0x21:   //识别到电机ID1    //GIM8108-8
			CanFD_Message.command_type = command_type;
			CanFD_Message.direction = direction;                               //用于接收对比，无其他作用，数据在前面以及确定好了
			CanFD_Message.target_value = target_value;                         //编码器原始值,用于检查数据
			CanFD_Message.Control_Target = Control_Target * 0.00274658f;       //换算后的真实角度，单位度 
			CanFD_Message.rotate_speed = rotate_speed / 8;                     //换算成输出轴的速度               
			//控制操作
			break;
		case 0x22:   //识别到电机ID2    //GIM4310-36
			CanFD_Message.command_type = command_type;
			CanFD_Message.direction = direction;                               //用于接收对比，无其他作用，数据在前面以及确定好了
			CanFD_Message.target_value = target_value;                         //编码器原始值,用于检查数据
			CanFD_Message.Control_Target = Control_Target * 0.00061035f;       //换算后的真实角度，单位度 
			CanFD_Message.rotate_speed = rotate_speed / 36;                    //换算成输出轴的速度
			break;
		case 0x23:   //识别到电机ID3    //GIM4310-36
			CanFD_Message.command_type = command_type;
			CanFD_Message.direction = direction;                               //用于接收对比，无其他作用，数据在前面以及确定好了
			CanFD_Message.target_value = target_value;                         //编码器原始值,用于检查数据
			CanFD_Message.Control_Target = Control_Target * 0.00061035f;       //换算后的真实角度，单位度 
			CanFD_Message.rotate_speed = rotate_speed / 36;                    //换算成输出轴的速度
			break;
		case 0x24:   //识别到电机ID4    //GIM4310-10
			CanFD_Message.command_type = command_type;
			CanFD_Message.direction = direction;                               //用于接收对比，无其他作用，数据在前面以及确定好了
			CanFD_Message.target_value = target_value;                         //编码器原始值,用于检查数据
			CanFD_Message.Control_Target = Control_Target * 0.00219726f;       //换算后的真实角度，单位度 
			CanFD_Message.rotate_speed = rotate_speed / 10;                    //换算成输出轴的速度    
			break;
		case 0x25:   //识别到电机ID5    //GIM4310-10
			CanFD_Message.command_type = command_type;
			CanFD_Message.direction = direction;                               //用于接收对比，无其他作用，数据在前面以及确定好了
			CanFD_Message.target_value = target_value;                         //编码器原始值,用于检查数据
			CanFD_Message.Control_Target = Control_Target * 0.00219726f;       //换算后的真实角度，单位度 
			CanFD_Message.rotate_speed = rotate_speed / 10;                    //换算成输出轴的速度    
			break;
		case 0x26:   //识别到电机ID6    //GIM4305-10
			CanFD_Message.command_type = command_type;
			CanFD_Message.direction = direction;                               //用于接收对比，无其他作用，数据在前面以及确定好了
			CanFD_Message.target_value = target_value;                         //编码器原始值,用于检查数据
			CanFD_Message.Control_Target = Control_Target * 0.00219726f;       //换算后的真实角度，单位度 
			CanFD_Message.rotate_speed = rotate_speed / 10;                    //换算成输出轴的速度    
			break;
		
	}
}




//FIFO0新消息接收中断
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (RxFifo0ITs == FDCAN_IT_RX_FIFO0_NEW_MESSAGE)  //如果是FIFO0新消息
    {

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, CANFD_RxData) == HAL_OK)
        {
            /* 只处理标准帧且长度为 8 */
            if (RxHeader.IdType == FDCAN_STANDARD_ID && RxHeader.DataLength == FDCAN_DLC_BYTES_8 )
            {
				//可以在这进行ID判断，符合的接收，但是用JLink看看不出来，因为在外面用CANFD_RxData接收了，可以自己定义一个变量看
                CANFD_ReceiveDate(CANFD_RxData, RxHeader.Identifier, 8);
            }
        }
    }
}




//// 在错误回调中增加总线恢复逻辑
//void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
//{
//  // 简单恢复：任何错误都重启CAN
//  HAL_FDCAN_Stop(hfdcan);
//  HAL_Delay(10);
//  HAL_FDCAN_Start(hfdcan);
//  HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
//}



//Timer7的8KHz定时中断，用于CAN接收处理
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	static uint16_t i=0;
  if (htim->Instance == TIM7)          // 125us 到
  { 
	  i++;
	  if(i>=4)   //1K发送频率
	  {
		  i=0;
		  

	  }
  }
}



