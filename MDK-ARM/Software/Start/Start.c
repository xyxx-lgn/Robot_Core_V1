#include "Start.h"


//UART2
uint8_t rx_buffer[100];//接收数组
uint8_t rx_len = 0; //接收到的数据长度
extern DMA_HandleTypeDef hdma_usart2_rx;

void Enable_IT(void)
{
	//1.初始化TIM7定时器中断     1ms定时中断
	HAL_TIM_Base_Start_IT(&htim7);   //使能中断
//	HAL_TIM_Base_Stop(&htim15);       //关闭中断
	
	
//	FIR_DSP_Init();      //滤波器初始化
	CANFD_Init_Config(); //CAN初始化配置

	
    //2-3.中断与DMA开启
//	__HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);    //一字节空闲IDLE中断，(1+8+1)/波特率(115200) = 86.8us
//	HAL_UART_Receive_DMA(&huart2,rx_buffer,100);	//固定字节DMA接收	

	HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_buffer, sizeof(rx_buffer));   //收数据直到空闲(IDLE),通过 RxEventCallback传输Size
	__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT); //半传输中断

	
}
