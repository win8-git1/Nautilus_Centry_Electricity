#ifndef CAN_TRANSMIT_H
#define CAN_TRANSMIT_H
#include "Small_Yaw.h"
extern void Small_Yaw_Error_Send(void);
extern void Small_Yaw_Normal_Send(void);
extern void Shoot_Error_Send(void);
extern void Shoot_Normal_Send(void);
extern void Fold_Motor_Normal_Send(void);
extern void Pitch_Normal_Send(void);
extern void Small_Yaw_Motor_Current_DisTribute(void);
#endif