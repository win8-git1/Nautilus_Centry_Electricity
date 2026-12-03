#ifndef __SUPERCAP_H
#define __SUPERCAP_H

#include "bsp_can.h"

typedef struct
{
    unsigned char mode;
    float Kp;
    float Ki;
    float Kd;
    float T;

    float max_out;
    float min_out;
    float max_iout;
    float min_iout;
    float set;
    float fdb;

    float out;
    float Pout;
    float Iout;
    float Dout;
    float Dbuf[3];
    float error[3];

} pid_cap_t;
typedef enum 
{
  normol_cap=0,//正常超级电容模式
  just_out=1,//只电容放电
  wireless_in=2,//无线充电模式
}cap_state_t;

typedef struct
{
    uint8_t cap_percent;//电容容量
    uint8_t If_wireless_wrong;//无线充电是否失败 ，失败需要上位机重置失败标志位
    uint8_t wireless_state;//当前无线充电状况
    uint8_t cap_wrong_code;//电容错误码
    cap_state_t cap_state;//当前电容情况
    float real_power;//当前真实功率
    float cap_v;//超电电压
    float cap_c;//电容电流
    float dcdc_c;
}SuperCAp_t;
extern  SuperCAp_t SuperCAP ;
#define ERR_V_HIGH                    (1u << 0)
#define ERR_V_LOW                     (1u << 1)
#define ERR_C_ERROR                   (1u << 2)
#define ERR_C_HIGH                    (1u << 3)
#define ERR_BUCKBOOST                 (1u << 4)
#define ERR_CAN                       (1u << 5)
#define ERR_MASK                      (0x0000FFFF)
#define CAP_LOW                       (1u << 16)
#define CAP_INING                     (1u << 17)
#define CAP_OUTING                    (1u << 18)
#define CAP_FULL                      (1u << 19)
#define CAP_MASK                      (0xFFFF0000)


float PID_cap_calc(pid_cap_t *pid, float ref, float set);
extern void SupPower_Mode_Change(void);


#endif
