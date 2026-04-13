#ifndef __MY_CAN_H_
#define __MY_CAN_H_

#include "ALL_H.h"

extern FDCAN_TxHeaderTypeDef TxHeader;
extern FDCAN_RxHeaderTypeDef RxHeader;
extern uint8_t CANFD_TxData[8];
extern uint8_t CANFD_RxData[8];
extern uint8_t Motor_Can_ID[6];

void CANFD_Init_Config(void);
uint8_t CANFD_Send(uint8_t motor_id,uint8_t command_type,uint32_t target_value,uint8_t direction,uint16_t rotate_speed);
void CAN_Send_Motor(uint8_t Motor_ID,uint8_t command_type,float Control_Target,uint8_t direction,uint16_t Motor_Speed);
void CANFD_ReceiveDate(uint8_t * recbuf,uint16_t Identifier,uint16_t len);
#endif
