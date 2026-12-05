
#ifndef _CAN_COMMUNICATE_H
#define _CAN_COMMUNICATE_H

#include "MyProject.h"


/******************************************************************************/
#define  CAN_BUFFER_SIZE  128
/******************************************************************************/
extern  CanRxMsg can_rx[CAN_BUFFER_SIZE];
extern  uint32_t  can_rxw,can_rxs;
/******************************************************************************/
void can_closeloop(void);
void can_readVoltage(void);
void can_SetAbsAng(int32_t ang1,int32_t ang2);
void can_SetRelAng(int32_t ang1,int32_t ang2);
void can_PVTcommand(int32_t ang1,uint16_t vel1, uint8_t per1,int32_t ang2,uint16_t vel2, uint8_t per2);

void CANcommander_run(void);
/******************************************************************************/


#endif
