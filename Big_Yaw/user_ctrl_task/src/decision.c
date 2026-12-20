
/**
  ************************************* Copyright ******************************
  * FileName   : decision.c
  * Version    : v2.1
  * Author     : 周灿
  * Number     : 15271187610
  * Date       : 2025-8-1
  * Description:    哨兵电控决策，后续改到上位机上，调试较为困难且复杂，上限太低了
  * Function List:
  	1. ....
  	   <version>:
  <modify staff>:
  		  <data>:
   <description>:
  	2. ...
  ******************************************************************************
 *根据建图的起始点来改代码  下列是所涉及到的协议，但是目前坐标系很不统一，比较麻烦
 1云台手标点坐标需要修改map_control_fill
 2云台手小地图哨兵路径提示需要改Path_display
 3导航点推送至导航端Navigation_Tx_Send(&navigation_tx);
 4所有涉及到目前哨兵位置的也就是导航发送过来的当前位置都需要看,因为当前导航发过来的坐标是里程计坐标，也就是从程序运行起来相对于你程序起始点的坐标而不是相对于零点的坐标，后续有可能更换，目前不确定
*******************************************************************/

#include "decision.h"
#include "bsp_transmit.h"
#include "cmsis_os2.h"
#include "system.h"
#include "dm_02_rc_control.h"
#include <stdlib.h>
#include "referee.h"
#include "stdbool.h"
//#include "Nautilus_Vision.h"
#include "CAN_receive.h"
#include "navigation.h"
#include "struct_typedef.h"
#include "stdbool.h"
#include "string.h"
#include "math.h"
#include "navigation.h"
#include "ins_task.h"
#include "Sentry_cmd.h"
#include "detect.h"
#include "Nautilus_UI.h"
#include "freertos.h"
#include "task.h"
/*导航点决策*/

decision_t decision;
Sentry_cmd_t Sentry_cmd_send;
//和雷达通信发送数据
rada_tx_info_t rada_tx_data;

//每场场前确定打不打工程
//#define if_shoot_Engineer
//建图后确定到底是哪方建图的
#define RED_START_NAVIGATION // 确定红方开始建图
//提前写好蓝方建图和红方建图的代码在家里测试好了之后，去了比赛就可以快速修改
//总共14个点位

//float Red_Navi_position[DECISION_POSITION_NUM][2]  = { {  3.79   , 7.99 },//9.96 3.69
//                                                       {  2.42  , 2.35 },
//                                                       {  10.35 , 14.27 },//10.75
//                                                       {  8.5 , 7.5 },
//                                                       {  8.5  , 7.5 },
//                                                       {  6.65 , 9.1 },
//                                                       {  6.28 , 6.84 },
//                                                       {  15.75,9.39},
//                                                       {  21.18, 5.67},
//                                                       {  23.80, 7.59},
//                                                       {  11.43, 4.36},
//                                                       {  21.18, 5.67},
//                                                       {  13.48, 8.98},
//                                                       {  8.9 , 7.5}};
float Red_Navi_position[DECISION_POSITION_NUM][2]  = { {  0   , 0 },//9.96 3.69
                                                       {  2.42  , -2.35 },//训练
                                                       {  10.35 , 14.27 },//10.75
                                                       {  8.5 , 7.5 },
                                                       {  8.5  , 7.5 },
                                                       {  6.65 , 9.1 },
                                                       {  6.28 , 6.84 },
                                                       {  15.75,9.39},
                                                       {  21.18, 5.67},
                                                       {  23.80, 7.59},
                                                       {  11.43, 4.36},
                                                       {  21.18, 5.67},
                                                       {  4,-3},//训练
                                                       {  8.9 , 7.5}};
//数据位数据
__attribute__ ((section(".RAM_D1"), aligned(32)))  uint8_t centry_rada_data_tx[DATA_LENTH_TX];
//总数据
__attribute__ ((section(".RAM_D1"), aligned(32)))  uint8_t centry_rada_tx_buf[CENTRY_RADA_DATA_TX_BUF];
/******通信错误检测*****8*/
int iiipp;
int huug;
 int hurt_time=0;
   int seq_error_time;
  int last_seq;
  int if_get_map_msg=0;
  int navigation_lost_time;
 void Navigation_judge_seq(navigation_rx_t *data)
{


  if(last_seq==navigation_rx.seq)
  {
    seq_error_time++;
  }
  else
  {

    seq_error_time=0;
  }

  if((seq_error_time>5000))
  {navigation_lost_time++;
//    memset(&navigation_rx,0,sizeof(navigation_rx));
    navigation_rx.if_lost_navi=1;
    navigation_rx.if_arrived=1;
    navigation_rx.navi_vx=0;
    navigation_rx.navi_vy=0;
    navigation_rx.tunnel_yaw_error=0;
    navigation_rx.navigate_yaw_target=INS.YawTotalAngle;

    if(game_state.game_progress==0x04)
    {
      navigation_rx.need_tunnel=1;
    }
    else
    {
      navigation_rx.need_tunnel=0;
    }
  }

      last_seq = navigation_rx.seq;
}

void judge_usart_seq(big_yaw_rx_message_t *data)
{
  if(data->buff_seq==data->last_seq)
  {
    data->usart_rx_error_count++;

  }
  else
  {
    data->last_seq=data->buff_seq;
    data->usart_rx_error_count=0;//如果新数据包的序列号和上一个数据包的序列号不一样，说明接收成功，错误计数清零
    //TODO 处理数据
  }

  if(data->usart_rx_error_count>100)
  {
    //TODO 处理断开连接的情况
//   data->small_fold_state=fold_gimbal_back_mid_ing;
//   data->if_vision_on=0;
//   data->if_shoot_motor_on=0;

  }

}
int number_staclkl=0;
int decision_tx_counter;
void Start_Decision_Task(void const * argument)
{
 Decision_Init(&decision);
 hurt_time=420;


 decision.If_point_change=0;
 memset(&decision,0,sizeof(decision_t));
 decision.Cmd_condition.if_update=1;
 memset(&Sentry_cmd_send,0,sizeof(Sentry_cmd_t));
 navigation_rx.sentry_attitude_switch=3;

//decision.decision_mode=guard;
 huug++;
// decision.Judge_condition.IF_Arrived=

 #ifdef if_shoot_Engineer
 Red_Navi_position[ENEMY_OUTPOST_PROTECT_POINT][0]=12.09;
 Red_Navi_position[ENEMY_OUTPOST_PROTECT_POINT][1]=8.9;

 #endif
    for(;;)
    {
		number_staclkl=uxTaskGetStackHighWaterMark(NULL);
        /*决策信息处理相关任务函数*/
        //导航决策处理
        Decison_State_Ctl(&decision);

        //击打决策处理;
        sentry_shoot_decision(&decision);
        //解析裁判系统信息
        get_referr_data();
        //导航点填充
        //  decision_point_fill();
        /**通信相关任务函数**/
        //Navigation_judge_seq(&navigation_rx);
        //裁判系统通信
        Sentry_cmd_decision(&decision);
        /*导航通信*/
        Navigation_Tx_Send(&navigation_tx);
        osDelay(1);
        decision_tx_counter++;
        if(decision_tx_counter==20)
        {
            decision_tx_counter=0;
            Decision_Tx_Send(&Decision_tx);
            centry_communication_with_radar(&rada_tx_data);
            osDelay(1);
        }
    }
}
void AGV_auto_mode(decision_t *mode)
{
    //mnmnk++;
    if(game_state.game_progress==4)
    {
        mode->decision_mode=extreme;
    }
    else
    {
        //mnmnk++;
        mode->decision_mode=extreme;
    }
}

void get_referr_data()
{
    if( robot_status.robot_id <= 9 && robot_status.robot_id >0 )
    {
        decision.robot_data.robot_color = red ;
    }
    else if( robot_status.robot_id >= 101)
    {
        decision.robot_data.robot_color = blue ;
    }
    else
    {
        decision.robot_data.robot_color = NO_CONTACT ;
    }


    if(decision.robot_data.robot_color==red)
    {
        Robot_ID=UI_Data_RobotID_RSentry;
    }
    else
    {
        Robot_ID = UI_Data_RobotID_BSentry;
    }
}

//哨兵自主决策相关指令
uint16_t Last_HP;
uint16_t Last_projectile_allowance_17mm;
uint8_t sentry_attitude=3;
uint8_t sentry_decision_counter=0;
void Sentry_cmd_decision(decision_t *mode)
{

    if(game_state.game_progress==4)
    {
        sentry_decision_counter++;
        if(robot_status.current_HP==0)
        {
            mode->Cmd_condition.If_revive=1;
        }
        else
        {
            //是否复活
            mode->Cmd_condition.If_revive=0;
        }
        //是否买活
        mode->Cmd_condition.If_Immediately_Revive=0;

        mode->Cmd_condition.Exchange_Projectile_Num=0;
        //将要兑换的发弹量
        mode->Cmd_condition.remote_exchange_projectile_count=0;
        //
        mode->Cmd_condition.remote_exchange_HP_count=0;
        mode->Cmd_condition.attitude_mode=sentry_attitude;
        //是否打符
        mode->Cmd_condition.sentry_judge_big_buff=0;


        Sentry_Cmd_Fill(&Sentry_cmd_send,
                mode->Cmd_condition.If_revive,
                mode->Cmd_condition.If_Immediately_Revive,
                mode->Cmd_condition.Exchange_Projectile_Num,
                mode->Cmd_condition.If_remote_exchange_HP,
                mode->Cmd_condition.attitude_mode,
                mode->Cmd_condition.sentry_judge_big_buff);

    }
    else
    {
        memset(&mode->Cmd_condition,0,sizeof(Cmd_condition_t));
        mode->Cmd_condition.attitude_mode=3;
        Sentry_Cmd_Fill(&Sentry_cmd_send,mode->Cmd_condition.If_revive,mode->Cmd_condition.If_Immediately_Revive,
                mode->Cmd_condition.Exchange_Projectile_Num,mode->Cmd_condition.If_remote_exchange_HP,
                mode->Cmd_condition.attitude_mode,mode->Cmd_condition.sentry_judge_big_buff);
    }

    UI_SendSentry(&Sentry_cmd_send);

}


int kmnjnk;
void Decision_Init(decision_t *mode)
{
kmnjnk++;

  mode->point=INIT_PACK_POINT;
}

//
//目前是分区赛决策
void Decison_State_Ctl(decision_t *mode)
{

    if(game_state.game_progress==4)
    {
        //决策判断条件处理
        Judge_Continuous_Handle(&decision.Judge_condition);
    }
    else
    {
        //决策条件清零
        mode->decision_mode=extreme;
        //  mode->decision_mode=guard;
        mode->if_get_map_msg=0;
        mode->if_get_radar_msg=0;
        If_Point_arrived();
        judge_if_location_over(&decision.Judge_condition);
        //  mode->Judge_condition.IF_Arrived = judge_if_location_over();
        // mode->Judge_condition.IF_10s_NotHurted = 1;
        judge_if_nothurt(&mode->Judge_condition);
        mode->Judge_condition.IF_3s_NotFound = 1;
        mode->Judge_condition.IF_5s_NotFound = 1;
        mode->Judge_condition.IF_10s_NotFound = 1;
        mode->Judge_condition.IF_HP_Less_50 = 0;
        mode->Judge_condition.IF_HP_Less_100 = 0;
        mode->Judge_condition.If_enemy_outpost_lock=0;
        mode->Judge_condition.IF_3s_NotHurted=1;
        mode->Judge_condition.IF_5s_NotHurted=1;
       // if_update=0;
        hurt_time=430;
        decision.keyboard_disable=0;
        memset(&map_command,0,sizeof(map_command));
        mode->point=INIT_PACK_POINT;
    }
}

void judge_if_keyboard_disable(decision_t *mode)//判断是否一键失能
{
//   if(if_update==1&&map_command.cmd_keyboard=='D')
//   {
//     mode->keyboard_disable=1;
//   }
//   else if(if_update==1&&map_command.cmd_keyboard=='A')
//   {
//     mode->keyboard_disable=0;
//   }
}

void sentry_test_decision(decision_t *mode)
{
  if(mode->Judge_condition.IF_HP_Less_100)
  {
    mode->point=WE_DEPOT_POINT;
  }
  else
  {
    mode->point=CENTRL_HIGH_POINT;
  }
}

int get_clear_count=0;
//uint8_t navi_state_get;
uint8_t if_navi_receive=0;
int rx_point_lose;
void sentry_auto_decision(decision_t *mode)
{


}
void air_control_ctl(decision_t *mode)
{
  mode->point=MANUAL_POINT;
}

void map_control_fill(decision_t *mode)
{

   if(decision.if_get_map_msg == 1&&(map_command.target_position_x)>0&&(map_command.target_position_x<28)
   &&(map_command.target_position_y>0)&&map_command.target_position_y<15)
   {
           if(decision.robot_data.robot_color==red)
       {
         #ifdef RED_START_NAVIGATION
           Red_Navi_position[MANUAL_POINT][0]=map_command.target_position_x;
           Red_Navi_position[MANUAL_POINT][1]=map_command.target_position_y;
       }
       else
       {
           Red_Navi_position[MANUAL_POINT][0]=28-map_command.target_position_x;
           Red_Navi_position[MANUAL_POINT][1]=15-map_command.target_position_y;
       }

   #else

   #endif
   }
   else
   {
    Red_Navi_position[MANUAL_POINT][0]=0;
    Red_Navi_position[MANUAL_POINT][1]=0;
   }

  //将坐标系转换为导航坐标系

}
void decision_point_fill()
{

}
uint8_t if_close_to_des;//是否靠近目标点
float navigation_x,navigation_y;
  float current_x,current_y;
void If_Point_arrived()
{


  if(navigation_rx.if_arrived == 1)
  {
    decision.Judge_condition.IF_Arrived=1;
  }
  else
  {
    decision.Judge_condition.IF_Arrived=0;
  }

}
// 判断基地是否扣血


/*检测是否10s 5s 3s未受击打*/
bool judge_if_nothurt(Judge_condition_t *mode)
{

  static uint16_t Last_HP;



  if(Last_HP-robot_status.current_HP>=10)
  {
   hurt_time=game_state.stage_remain_time;
  }



    if(hurt_time-game_state.stage_remain_time>10)
  {
   mode->IF_10s_NotHurted=1;
  }
  else mode->IF_10s_NotHurted=0;

  if(hurt_time-game_state.stage_remain_time>10)
  {
   mode->IF_5s_NotHurted=1;
  }
  else mode->IF_5s_NotHurted=0;

    if(hurt_time-game_state.stage_remain_time>3)
  {
   mode->IF_3s_NotHurted=1;
  }
  else mode->IF_3s_NotHurted=0;

  Last_HP=robot_status.current_HP;
  if(  mode->IF_3s_NotHurted==1)
  {
	  return true;
  }
  else
  {
	   return false;
  }
}

//void judge_if_hp_less_100(Judge_condition_t *mode)
//{
//
//}
/*检测是否到达导航点*/
void judge_if_location_over(Judge_condition_t *mode)
{

  if(navigation_rx.if_arrived==1)//已到达
  {
    mode->IF_Arrived=1;
  }
  else
  {
    mode->IF_Arrived=0;
  }
}

void judge_if_allowance_less_50(Judge_condition_t *mode)
{
  if(projectile_allowance.projectile_allowance_17mm<30)
  {
    mode->IF_allowance_less_50=1;
  }
  else mode->IF_allowance_less_50=0;
}

void judge_if_allowance_less_100(Judge_condition_t *mode)
{
  if(projectile_allowance.projectile_allowance_17mm<70)
  {
    mode->IF_allowance_less_100=1;
  }
  else mode->IF_allowance_less_100=0;
}

void judge_if_HP_less_200(Judge_condition_t *mode)
{
   if(robot_status.current_HP<=150)
   {
     mode->If_hp_less_200=1;
   }
   else mode->If_hp_less_200=0;
}

//判断血量是否低于100
void judge_if_HP_less_100(Judge_condition_t *mode)
{
    if(robot_status.current_HP<=150)
    {
        mode->IF_HP_Less_100=1;
    }
    else
    {
        mode->IF_HP_Less_100=0;
    }
}


//判断血量是否低于150
void judge_if_HP_less_50(Judge_condition_t *mode)
{
   if(robot_status.current_HP<=70)
   {
     mode->IF_HP_Less_50=1;
   }
   else mode->IF_HP_Less_50=0;
}



//判断己方前哨站是否被击毁

//判断发射机构是否锁住
void judge_if_fire_lock(Judge_condition_t *mode)
{

 static uint16_t lock_time;
   if(robot_status.current_HP==0&&robot_status.power_management_shooter_output==0)
   {
     mode->IF_fire_lock=1;
   }
  if(robot_status.power_management_shooter_output==1)
  {
    mode->IF_fire_lock=0;
  }
}




void judge_if_HP_recover(Judge_condition_t *mode)
{

  if(robot_status.current_HP==400)
  {
    mode->IF_HP_recover=1;
  }
  else if(robot_status.current_HP<100)
  {
    mode->IF_HP_recover=0;
  }

}



/*根据导航与遇敌情况以及受击情况来自主选择底盘模式  联盟赛一直陀螺，根据速度输入来分配陀螺和移动的速度分配*/

//哨兵初始血量为400

//运动决策
void Judge_Continuous_Handle(Judge_condition_t *mode)
{
  if(game_state.game_progress==4)
  {

  //无关颜色的
       If_Point_arrived();
       judge_if_location_over(mode);
       judge_if_nothurt(mode);
       judge_if_HP_less_100(mode);

    //有关颜色的
  }
}



void judge_if_need_to_protect(Judge_condition_t *mode)
{
  temp_data_u16 hero_x,hero_y,infantry_3_x,infantry_3_y,infantry_4_x,infantry_4_y;


  //雷达站回传数据
  hero_x.seg_buf[0]=robot_interaction_data.data[0];
  hero_x.seg_buf[1]=robot_interaction_data.data[1];
  hero_y.seg_buf[0]=robot_interaction_data.data[2];
  hero_y.seg_buf[1]=robot_interaction_data.data[3];
  infantry_3_x.seg_buf[0]=robot_interaction_data.data[4];
  infantry_3_x.seg_buf[1]=robot_interaction_data.data[5];
  infantry_3_y.seg_buf[0]=robot_interaction_data.data[6];
  infantry_3_y.seg_buf[1]=robot_interaction_data.data[7];
  infantry_4_x.seg_buf[0]=robot_interaction_data.data[8];
  infantry_4_x.seg_buf[1]=robot_interaction_data.data[9];
  infantry_4_y.seg_buf[0]=robot_interaction_data.data[10];
  infantry_4_y.seg_buf[1]=robot_interaction_data.data[11];

//  hero_x=robot_interaction_data.data[0];
//  hero_x=robot_interaction_data.data[1];
//  infantry_3_x=robot_interaction_data.data[2];
//  infantry_3_y=robot_interaction_data.data[3];
//  infantry_4_x=robot_interaction_data.data[4];
//  infantry_4_y=robot_interaction_data.data[5];


  if(decision.robot_data.robot_color==red)
  {
    if((hero_x.real_data>0&&hero_x.real_data<1100))
        {
          mode->IF_need_to_protect=1;
        }
        else mode->IF_need_to_protect=0;
  }
  else if(decision.robot_data.robot_color==blue)
  {
    if((hero_x.real_data>1700&&hero_x.real_data<2800))
        {
          mode->IF_need_to_protect=1;
        }
        else mode->IF_need_to_protect=0;
  }
  mode->IF_need_to_protect=0;
}



//
void sentry_shoot_decision(decision_t *mode)
{
  judge_if_shoot(mode);//判断是否击打某些车体
}


void judge_if_shoot(decision_t *mode)
{
   if(game_state.game_progress!=4)
   {
     mode->Vision_ByteBits.shoot_Hero=1;
     mode->Vision_ByteBits.shoot_Engineer=0;
     mode->Vision_ByteBits.shoot_infantr3=1;
     mode->Vision_ByteBits.shoot_infantr4=1;
     mode->Vision_ByteBits.shoot_Sentry=1;
     mode->Vision_ByteBits.shoot_outpost=1;
     mode->Vision_ByteBits.shoot_base=1;

   }
   else
   {
      if(toe_offline[MAP_MESSAGE_TOE].communication_state==COMMUNICATION_NONE)
      {
     mode->Vision_ByteBits.shoot_Hero=1;
     mode->Vision_ByteBits.shoot_Engineer=0;
     mode->Vision_ByteBits.shoot_infantr3=1;
     mode->Vision_ByteBits.shoot_infantr4=1;
     mode->Vision_ByteBits.shoot_Sentry=1;
     mode->Vision_ByteBits.shoot_outpost=1;
     mode->Vision_ByteBits.shoot_base=1;
      }
      else
      {
        mode->Vision_ByteBits.shoot_Hero=judge_if_shoot_hero(enemy_robot_hp.enemy_heavyengineer_hp);
        mode->Vision_ByteBits.shoot_Engineer=0;
        mode->Vision_ByteBits.shoot_infantr3=judge_if_shoot_infantr3(enemy_robot_hp.enemy_infantry3_hp);
        mode->Vision_ByteBits.shoot_infantr4=judge_if_shoot_infantr4(enemy_robot_hp.enemy_infantry4_hp);
//        mode->Vision_ByteBits.shoot_Sentry=judge_if_shoot_sentry(enemy_robot_hp.current_HP);
        // mode->Vision_ByteBits.shoot_outpost=judge_if_shoot_outpost(robot_interaction_data.data[12]);
        // mode->Vision_ByteBits.shoot_base=judge_if_shoot_base(robot_interaction_data.data[12]);
      }
   }



}

//  static uint16_t wait_tim3 = 0;
//  static uint16_t wait_tim10 = 0;
//  static uint16_t last_hp;

//   uint16_t wait_tim3 = 0;
//   uint16_t wait_tim10 = 0;
//   uint16_t last_hp;

 bool judge_if_shoot_hero(int16_t robot_hp)
{
  bool res;
  static uint16_t wait_tim3 = 0;
  static uint16_t wait_tim30 = 0;
  static uint16_t last_hp;
  static uint8_t if_hp_recovery=0;


  if(robot_hp<=45 &&robot_hp>0 && last_hp==0)
  {
   wait_tim30 = game_state.stage_remain_time;
   if_hp_recovery=0;
  }

  if(robot_hp>=200)
  {
    if_hp_recovery=1;
  }

   if(((wait_tim30-game_state.stage_remain_time<25)&&(wait_tim30-game_state.stage_remain_time>=0))
      &&if_hp_recovery==0
      )
      {
       res=0;
      }
    else
      res=1;

   last_hp = robot_hp;

   return res;
}


 bool judge_if_shoot_Engineer(int16_t robot_hp)
{
  bool res;

  static uint16_t wait_tim3 = 0;
  static uint16_t wait_tim30 = 0;
  static uint16_t last_hp;
  static uint8_t if_hp_recovery=0;

  if(robot_hp<=60 && robot_hp>0 && last_hp==0)
  {
   wait_tim30 = game_state.stage_remain_time;
  }

  if(robot_hp>=200)
  {
    if_hp_recovery=1;
  }

   if(((wait_tim30-game_state.stage_remain_time<25)&&(wait_tim30-game_state.stage_remain_time>=0))
      && if_hp_recovery==0
      )
//      ||(game_state.stage_remain_time>360)//考虑直接干掉工程
      {
       res=0;
      }
    else
      res=1;

   last_hp = robot_hp;

   return res;


}

 bool judge_if_shoot_infantr3(int16_t robot_hp)
{
  bool res;

  static uint16_t wait_tim3 = 0;
  static uint16_t wait_tim30 = 0;
  static uint16_t last_hp;
  static uint8_t if_hp_recovery=0;

  if(robot_hp<=40 &&robot_hp>0 && last_hp==0)
  {
   wait_tim30 = game_state.stage_remain_time;
   if_hp_recovery=0;
  }

  if(robot_hp>=150)
  {
    if_hp_recovery=1;
  }

   if(((wait_tim30-game_state.stage_remain_time<25)&&(wait_tim30-game_state.stage_remain_time>=0)
       &&if_hp_recovery==0))
      {
       res=0;
      }
    else
      res=1;

   last_hp = robot_hp;

   return res;
}

 bool judge_if_shoot_infantr4(int16_t robot_hp)
{
  bool res;

  static uint16_t wait_tim3 = 0;
  static uint16_t wait_tim30 = 0;
  static uint16_t last_hp;
  static uint8_t if_hp_recovery=0;

  if(robot_hp<=40 &&robot_hp>0 && last_hp==0)
  {
   wait_tim30 = game_state.stage_remain_time;
   if_hp_recovery=0;
  }

  if(robot_hp>=150)
  {
    if_hp_recovery=1;
  }

   if(((wait_tim30-game_state.stage_remain_time<25)&&(wait_tim30-game_state.stage_remain_time>=0)
       &&if_hp_recovery==0))
      {
       res=0;
      }
    else
      res=1;

   last_hp = robot_hp;

   return res;
}
 bool judge_if_shoot_sentry(int16_t robot_hp)
{
  bool res;

  static uint16_t wait_tim3 = 0;
  static uint16_t wait_tim30 = 0;
  static uint16_t last_hp;
  static uint8_t if_hp_recovery=0;

  if(robot_hp<=40 &&robot_hp>0 && last_hp==0)
  {
   wait_tim30 = game_state.stage_remain_time;
   if_hp_recovery=0;
  }

  if(robot_hp>=150)
  {
    if_hp_recovery=1;
  }

   if(((wait_tim30-game_state.stage_remain_time<25)&&(wait_tim30-game_state.stage_remain_time>=0)
       &&if_hp_recovery==0))
      {
       res=0;
      }
    else
      res=1;

   last_hp = robot_hp;

   return res;
}
bool judge_if_shoot_outpost(uint16_t outpost_hp)
{
  bool res=0;

   if((decision.point==ENEMY_OUTPOST_POINT||decision.point==CENTRL_HIGH_POINT))
  {
    res=1;
  }
  else
  {
     res=0;
  }

  return res;
}
bool judge_if_shoot_base(int16_t outpost_hp)
{
  bool res=0;
  if(outpost_hp>0)
  {
    res=0;
  }
  else res=1;

  return res;
}
void  centry_communication_with_radar(rada_tx_info_t *data)
{
    /* 清零：当前 if/else 分支尚未填充数据，避免把栈上残留当成雷达数据发出去 */
    uint8_t data_tx_buf[DATA_LENTH_TX] = {0};
    if(game_state.game_progress==4)
    {

    }
    else
    {

    }
    Centry_Rada_Com_Run(data_tx_buf);
}

HAL_StatusTypeDef referee_state;
void Centry_Rada_Com_Run(uint8_t  *centry_com_buf)
{
   UI_Datahead_t UI_Datahead;
   if(centry_com_buf==NULL)
   {
       return;
   }
//   cmd->attitude_mode=1;
//	   cmd->if_revive=1;

   uint16_t CMD_ID;
   //数据帧帧头结构体： 5字节
   UI_Datahead.UI_Packhead.SOF = UI_SOF;
   UI_Datahead.UI_Packhead.Seq = UI_Seq;
   //数据段长度
   UI_Datahead.UI_Packhead.Data_Length = CENTRY_RADA_DATA_TX_BUF - 9;

   memcpy(centry_rada_tx_buf, &UI_Datahead.UI_Packhead, 5);

   append_CRC8_check_sum(centry_rada_tx_buf, 5);
   //cmdid 命令码
   CMD_ID = 0x0301;
   memcpy(centry_rada_tx_buf + 5, &CMD_ID, 2);
   //实际数据帧的DATA
   UI_Datahead.UI_Data_Operate.Data_ID = CENTRY_RADA_SUB_MESSAGE_ID;
   //蓝方
   if(robot_status.robot_id==107)
   {
        UI_Datahead.UI_Data_Operate.Sender_ID = UI_Data_RobotID_BSentry;
        UI_Datahead.UI_Data_Operate.Receiver_ID = UI_Data_RobotID_BRadar;
   }
   else //if(robot_status.robot_id==7)
   {
       //发送者id
        UI_Datahead.UI_Data_Operate.Sender_ID = UI_Data_RobotID_RSentry;
        //接收者id
        UI_Datahead.UI_Data_Operate.Receiver_ID = UI_Data_RobotID_RRadar;
   }

   memcpy(centry_rada_tx_buf + 7, &UI_Datahead.UI_Data_Operate, 6);

   memcpy(centry_rada_tx_buf + 13, centry_com_buf, DATA_LENTH_TX);
   //CRC加两个字节
    append_CRC16_check_sum(centry_rada_tx_buf, CENTRY_RADA_DATA_TX_BUF);
	SCB_CleanDCache_by_Addr((uint8_t *)&centry_rada_tx_buf,CENTRY_RADA_DATA_TX_BUF);

    referee_state  = HAL_UART_Transmit_DMA(&huart10,centry_rada_tx_buf,CENTRY_RADA_DATA_TX_BUF);

// =     HAL_UART_Transmit(&huart6, data_pack, UI_Sentry_byte, 100);

   UI_Seq++;
}
