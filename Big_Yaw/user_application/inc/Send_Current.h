#ifndef SEND_CURRENT_H
#define SEND_CURRENT_H
#define MOTOR_DISABLED_4310   0
#define MOTOR_ENABLED_4310   1
extern void Trigger_Disable(void);
extern void Big_Yaw_Enable(void);
extern void Big_Yaw_Disable(void);
extern void Chassis_Send_Current(void);
extern void Big_Yaw_Set_Motor_Current(void);
extern void Chassis_Disable();
extern void Trigger_Send_Current();
extern void Trigger_Normal_Send();
#endif