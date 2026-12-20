#ifndef VOFA_VMC_H
#define VOFA_VMC_H
#include "main.h"
#include "usbd_cdc_if.h"
typedef struct
{
	float channel[8];
	unsigned char tail[4];
}vofa_tx_package_8_t;

typedef struct
{
	float channel[4];
	unsigned char tail[4];
}vofa_tx_package_4_t;
typedef struct
{
	float channel[2];
	unsigned char tail[4];
}vofa_tx_package_2_t;
// AA BB
extern void User_Vofa_Transmit_callback(TIM_HandleTypeDef *htim);
extern void Vofa_Init(void);
extern void VOFA_Tx_Data_2_USB(float data1,float data2);
extern void VOFA_Tx_Data_8_USB(float data1,float data2,float data3,float data4,float data5,float data6,float data7,float data8);
extern void VOFA_Tx_Data_4_USB(float data1,float data2,float data3,float data4);

extern void VOFA_Tx_Data_2(float data1,float data2);
extern void VOFA_Tx_Data_4(float data1,float data2,float data3,float data4);
extern void VOFA_Tx_Data_8(float data1,float data2,float data3,float data4,float data5,float data6,float data7,float data8);
//={0x00,0x00,0x80,0x7f}
#endif
