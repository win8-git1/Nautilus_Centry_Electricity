/*
 * @Author: 孙羽
 * @Date: 2023-06-05 23:52:39
 * @LastEditors: 赵立祥
 * @LastEditTime: 2026-11-16 23:30:33
 * @Telephone: 13356347292
 * @QQ:1637938206
 * @Description: 基于 RoboMaster 裁判系统串口协议附录 V1.6.1（20240122）
 *
 * Copyright (c) 2023 by ${git_name_email}, All Rights Reserved.
 */
#ifndef REFEREE_H
#define REFEREE_H

#include "main.h"

#include "protocol.h"

typedef enum
{
    RED_HEAVYENGINEER = 1,
    RED_STANDARD_1 = 3,
    RED_STANDARD_2 = 4,
    RED_STANDARD_3 = 5,
    RED_AERIAL = 6,
    RED_SENTRY = 7,
    RED_DART = 8,
    RED_RADAR = 9,
    RED_BASE = 10,
    R_OUTPOST = 11,

    BLUE_HEAVYENGINEER = 101,
    BLUE_STANDARD_1 = 103,
    BLUE_STANDARD_2 = 104,
    BLUE_STANDARD_3 = 105,
    BLUE_AERIAL = 106,
    BLUE_SENTRY = 107,
    BLUE_DART = 108,
    BLUE_RADAR = 109,
    BLUE_BASE = 110,
    B_OUTPOSR = 111,
} robot_id_t;

typedef enum
{
    PROGRESS_UNSTART        = 0, //比赛未开始
    PROGRESS_PREPARE        = 1,  //准备阶段
    PROGRESS_SELFCHECK      = 2,  //15s裁判系统自检
    PROGRESS_5sCOUNTDOWN    = 3,  //5s倒计时
    PROGRESS_BATTLE         = 4,  //比赛中
    PROGRESS_CALCULATING    = 5,  //比赛结算
} game_progress_t;

// winner_data
typedef enum
{
    DRAW = 0,
    RED_WIN,
    BLUE_WIN,
} winner_t;

// 机器人扣血原因的枚举
typedef enum
{
    ARMOR_HURTED = 0,
    REFEREE_OFFLINE,
    INITIAL_SPEEDING,
    SHOT_OVER_HEAT,
    CHASSIS_OVER_POWER,
    ARMOR_CRASH,

} HP_deduction_reason_t;


/** 0x0001
 *  比赛状态数据，固定 1Hz 频率发送
 *  服务器→全体机器人  */
typedef __packed struct
{
    uint8_t game_type : 4;  //比赛类型 1： UC 4:UL
    uint8_t game_progress : 4; //比赛进程 4
    uint16_t stage_remain_time; //。比赛剩余时间
    uint64_t SyncTimeStamp;
} game_state_t;

/** 0x0002
 *  比赛结果数据，比赛结束触发发送
 *  服务器→全体机器人  */
typedef __packed struct
{
    uint8_t winner;
} game_result_t;

/** 0x0003
 *  机器人血量数据，固定 3Hz 频率发送
 *  服务器→全体机器人  */
typedef __packed struct
{
    uint16_t we_1_robot_HP;   //一号重装机器人血量
    uint16_t reserved;          //工程没了，保留位
    uint16_t we_3_robot_HP;   //三号步兵血量
    uint16_t we_4_robot_HP;    //四号步兵血量
    int16_t damage_difference;    //己方全队总伤害和对方全队总伤害差值
    uint16_t we_7_robot_HP;     //哨兵血量
    uint16_t outpost_R_HP;    //红方R前哨血量
    uint16_t we_base_HP;    //己方基地血量
    uint16_t outpost_B_HP;    //蓝B方前哨血量
    uint16_t enemy_base_HP;   //敌方基地血量
    uint16_t we_control_degree;   //己方累计控制度
    uint16_t enemy_control_degree;  //对方累计控制度
}game_robot_HP_t;

/** 0x0101
 *  场地事件数据，固定 1Hz 频率发送
 *  服务器→己方全体机器人  */
typedef __packed struct
{
    // bit 0-2：己方补给站状态（3位）
    // uint32_t we_depot_front : 1;        // bit0：己方与兑换区不重叠的补给区占领状态
    // uint32_t we_depot_inside : 1;       // bit1：己方与兑换区重叠的补给区占领状态
    // uint32_t we_recharge_area : 1;      // bit2：己方补给区的占领状态（仅RMUL适用）
    // bit 0: 己方补给区状态(1位)
    uint32_t if_we_depot_activated : 1; //bit0 : 己方补给区激活状态状态 0 未激活
    // bit 1-4：己方能量机关状态（4位）
    uint32_t we_small_energy_mech : 2;  // bit1-2：小能量机关激活状态（0未激活/1已激活/2正在激活）
    uint32_t we_big_energy_mech : 2;    // bit3-4：大能量机关激活状态（0未激活/1已激活/2正在激活）
    //bit 5~12:基地，堡垒，增益点状态 ： 8位
    uint32_t R_fortress_gain_state : 3;   //bit5~7: 红方堡垒增益点状态

    uint32_t B_fortress_gain_state : 3;    //bit8~10 蓝方堡垒增益点状态

    uint32_t R_Base_gain_state : 3;   //bit 11~13 红方基地增益点状态

    uint32_t B_Base_gain_state : 3;   //bit 14~16 蓝方基地增益点状态

    uint32_t we_heights_gain_state : 1;//bit 17 己方制高点增益点状态

    uint32_t R_center_highland : 2;    // bit18-19：红方中央高地占领状态（0 为未激活；1 为己方激活；
                                       // 2 为对方激活。仅在己方控制此增益点对应阵地时发送，否则发送 3）

    uint32_t B_center_highland : 2;    // bit20-21：蓝方高地占领状态（0 为未激活；1 为己方激活；
                                       // 2 为对方激活。仅在己方控制此增益点对应阵地时发送，否则发送 3）
    uint32_t R_outpost_gain_state :3 ;  //bit22-24: R 前哨增益点激活状态
    uint32_t B_outpost_gain_state :3 ;  //bit25-27: B 前哨增益点激活状态

    uint32_t R_outpost_ctrl_state :2 ;  //bit28-29:  R 前哨阵地控制状态  0 为己方完全控制；1 为己方临时控制；2 为己方未控制 B 前哨阵地
    uint32_t B_outpost_ctrl_state :2 ;  //bit30-31: ：B 前哨阵地控制状态
    //第二个字节
    uint32_t R_base_ctrl_state :2 ;  //bit0~1: R基地阵地控制状态
    uint32_t B_base_ctrl_state :2 ;  //bit2~3: B 基地阵地控制状态
    uint32_t last_dart_hit_time : 9;   // bit 4-12：对方飞镖最后一次击中时间（9位，0-420）
    // bit 13-15：对方飞镖最后一次击中目标（3位）
    uint32_t last_dart_hit_target : 3;  // 0无/1前哨站/2基地固定/3基地随机固定/4基地随机移动/5基地末端移动/6：前哨站
    //红蓝双方高地
    uint32_t R_heighland_active_RMUL :2; //bit 16~17
    uint32_t R_heighland_ctrl_RMUL :2 ;  //bit 18~19

    uint32_t B_heighland_active_RMUL :2; //bit 20~21
    uint32_t B_heighland_ctrl_RMUL :2 ; //bit 22~23
    //中央控制区
    uint32_t center_active_RMUL :2; //bit 24~25
    uint32_t center_ctrl_RMUL :2 ; //bit 26~27

    uint32_t reserved : 4;
} event_data_t;

/** 0x0104
 *  裁判警告数据，己方判罚/判负时触发发送，其余时间1HZ
 *  服务器→被处罚方全体机器人  */
typedef __packed struct
{

    // 己方最后一次受到判罚的等级：
    // 1：双方黄牌
    // 2：黄牌
    // 3：红牌
    // 4：判负
    uint8_t level;

    uint8_t offending_robot_id;

    uint8_t count;
} referee_warning_t;

/** 0x0105
 *  飞镖发射时间数据，固定 1Hz 频率发送
 *  服务器→己方全体机器人
 *  注：结构体总长度 = 1字节（剩余时间） + 2字节（飞镖信息） = 3字节，与协议表格完全匹配
 */
typedef __packed struct
{
    // 字节偏移0，大小1：己方飞镖发射剩余时间（单位：秒）
    uint8_t dart_remaining_time;

    // 字节偏移1，大小2（uint16_t）：飞镖信息位域（bit0~15）
    uint16_t recent_dart_hit_goal : 3;      // bit0-2：最近一次己方飞镖击中的目标
                                            // 0=默认/未击中 1=击中前哨站 2=击中基地固定目标,3=击中基地随机固定目标 4=击中基地随机移动目标 5=击中基地末端移动目标
    uint16_t opposing_recent_hit_count : 3; // bit3-5：对方最近被击中目标的累计击中次数（0~4）
    uint16_t we_selected_hit_goal : 3;      // bit6-8：飞镖当前选定的击打目标
                                            // 0=未选定/选定前哨站 1=选中基地固定目标 2=选中基地随机固定目标,3=选中基地随机移动目标 | 4=选中基地末端移动目标
    uint16_t reserved : 7;                  // bit9-15：保留位
} dart_remaining_time_t;

/** 0x0201
 *  机器人性能体系数据，固定 10Hz 频率发送
 *  主控模块→对应机器人  */
typedef __packed struct
{
    uint8_t robot_id;   //
    uint8_t robot_level;  //
    uint16_t current_HP;  //当前血量
    uint16_t maximum_HP;  //血量上限
    uint16_t shooter_barrel_cooling_value;  //射击热量每秒冷却值
    uint16_t shooter_barrel_heat_limit;  //射击热量上限
    uint16_t chassis_power_limit;  //底盘功率上限
	  float   bullet_speed_limit;    //射击初速度上限
    uint8_t power_management_gimbal_output : 1;  //bit:0 gimbal 输出,0为无输出，1为24v输出
    uint8_t power_management_chassis_output : 1; //底盘
    uint8_t power_management_shooter_output : 1;  //发射机构

} robot_status_t;

/** 0x0202
 *  实时功率热量数据，固定 10Hz 频率发送
 *  主控模块→对应机器人  */
typedef __packed struct
{
    uint16_t reserved1;
    uint16_t reserved2;
    float reserved3;
    uint16_t buffer_energy; //缓冲能量
    uint16_t shooter_17mm_barrel_heat; //当前热量
    uint16_t shooter_42mm_barrel_heat;
} power_heat_data_t;

/** 0x0203
 *  机器人位置数据，固定 1Hz 频率发送
 *  主控模块→对应机器人  */
typedef __packed struct
{
    float x; //本机器人位置 x 坐标，单位：m
    float y;
    float angle; //本机器人测速模块的朝向，单位：度，正北为 0 度
} robot_pos_t;

/** 0x0204
 *  机器人增益数据，固定 3Hz 频率发送
 *  服务器→对应机器人
 */
typedef __packed struct
{
    uint8_t recovery_buff;      // 字节偏移0，大小1：机器人回血增益（百分比）
    uint16_t cooling_buff;      // 字节偏移1，大小2：射击热量冷却增益具体值（修正为uint16_t，匹配协议）
    uint8_t defence_buff;       // 字节偏移3，大小1：机器人防御增益（百分比）
    uint8_t vulnerability_buff; // 字节偏移4，大小1：机器人负防御增益（百分比）
    uint16_t attack_buff;       // 字节偏移5，大小2：机器人攻击增益（百分比）

} buff_t;

/** 0x0206
 *  伤害状态数据，伤害发生后发送
 *  主控模块→对应机器人  */
typedef __packed struct
{
    uint8_t armor_id : 4;

    // 0：装甲模块被弹丸攻击导致扣血
    // 1：裁判系统重要模块离线导致扣血
    // 2：超级电容管理模块离线导致扣血
    // 5：装甲模块受到撞击导致扣血
    uint8_t HP_deduction_reason : 4;
    //命中事件序号，每发命中后递增 1，用于区分每一发命中（坐标系：以装
    //甲模块检测面的左下角为原点 O，沿检测面水平向右为 x 轴正方向、竖
    //直向上为 y 轴正方向建立的平面直角坐标系）
    uint16_t hit_sequence;
    //命中位置
    int16_t hit_position_x;
    int16_t hit_position_y;
} hurt_data_t;

/** 0x0207
 *  实时射击数据，弹丸发射后发送
 *  主控模块→对应机器人  */
typedef __packed struct
{

    //    1：17mm 弹丸
    //    2：42mm 弹丸
    uint8_t bullet_type;
    uint8_t shooter_number; //0：17mm 1：保留 2： 42
    uint8_t launching_frequency;
    float initial_speed;

} shoot_data_t;

/** 0x0208
 *  允许发弹量，固定 10Hz 频率发送
 *  服务器→己方英雄、步兵、哨兵、空中机器人  */
typedef __packed struct
{
    //允许发弹量
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    // 剩余金币数量
    uint16_t remaining_gold_coin;
    // 堡垒增益点提供的储备 17mm 弹丸允许发弹量 //与是否激活堡垒无关
    uint16_t projectile_allowance_fortress;
} projectile_allowance_t;

/** 0x0209
 *  机器人 RFID 状态，固定 3Hz 频率发送
 *  服务器→己方装有 RFID 模块的机器人
 *  注：结构体总长度 = 4字节（rfid_status） + 1字节（rfid_status_2） = 5字节，与协议表格完全匹配
 */
typedef __packed struct
{
    // 字节偏移0，4字节：32位增益点状态位域（bit0~bit31）
    __packed union
    {
        uint32_t rfid_status1;
        __packed struct
        {
            uint32_t we_supply_area_gain_point : 1;                 // bit0: 己方补给区增益点
            uint32_t we_assembl_area_gain_point : 1;                // bit1: 己方装配区增益点
            uint32_t R_base_gain_point : 1;                         // bit2: 红方基地增益点
            uint32_t B_base_gain_point : 1;                         // bit3: 蓝方基地增益点
            uint32_t R_fortress_gain_point : 1;                     // bit4 :红方堡垒增益点
            uint32_t B_fortress_gain_point : 1;                     // bit5: 蓝方堡垒增益点
            uint32_t R_center_hightland_gain_point : 1;             // bit6: 红方中央高地增益点
            uint32_t B_center_hightland_gain_point : 1;             // bit7: 蓝方中央高地增益点
            uint32_t R_outpost_gain_point : 1;                      // bit8： 红方前哨站增益点
            uint32_t B_outpost_gain_point : 1;                      // bit9: 蓝方前哨站增益点
            uint32_t we_heights_point_gain_point:1;                 // bit10: 我方制高点增益点
            //RMUL
            uint32_t R_highland_ctrl_area_rmul_gain_point_rmul:1;   //bit11红方高地控制区
            uint32_t B_highland_ctrl_area_rmul_gain_point_rmul:1;   //bit12蓝方高地增益区
            uint32_t center_ctrl_area_gain_point_rmul:1;            //bit13中央控制区


            uint32_t we_big_step_gain_point_below : 1;              // bit14: 己方中央高地下方二级大台阶
            uint32_t we_big_step_gain_point_above : 1;              // bit15: 己方中央高地上方二级大台阶
            uint32_t opposing_big_step_gain_point_below : 1;        // bit16: 对方中央高地下方二级大台阶
            uint32_t opposing_big_step_gain_point_above : 1;        // bit17: 对方中央高地上方二级大台阶

            uint32_t we_small_step_gain_point_below : 1;            // bit18: 己方公路下方小台阶
            uint32_t we_small_step_gain_point_above : 1;            // bit19: 己方公路上方小台阶
            uint32_t opposing_small_step_gain_point_below : 1;      // bit20: 对方公路下方小台阶
            uint32_t opposing_small_step_gain_point_above : 1;      // bit21: 对方公路上方小台阶
            //
            uint32_t we_tunnel_road_below : 1;                      // bit22: 己方隧道-公路下方
            uint32_t we_tunnel_road_mid : 1;                        // bit23: 己方隧道-公路中间
            uint32_t we_tunnel_road_above : 1;                      // bit24: 己方隧道-公路上方

            uint32_t gain_tunnel_near_center_highland_we_trapezoid_highland_lower:1;  //bit25 我方梯形高地处洞，低处
            uint32_t gain_tunnel_near_center_highland_we_trapezoid_highland_mid:1;   //bit26 我方梯形高地处洞，中间处
            uint32_t gain_tunnel_near_center_highland_we_trapezoid_highland_hight:1;  //bit27 我方梯形高地处洞，高处

            uint32_t gain_tunnel_far_center_highland_we_trapezoid_highland_far:1;  //bit28 我方原飞坡点靠近我方
            uint32_t gain_tunnel_far_center_highland_we_trapezoid_highland_mid:1;   //bit29  我方原飞坡点靠近洞
            uint32_t gain_tunnel_far_center_highland_we_trapezoid_highland_near:1;  //bit30 我方原飞坡点靠近敌方
            uint32_t reserved: 1;
            // uint32_t we_fortress_gain_points : 1;                   // bit17: 己方堡垒增益点
            // uint32_t we_outpost_gain_points : 1;                    // bit18: 己方前哨站增益点
            // uint32_t we_depot_gain_point : 1;                       // bit19: 己方非重叠补给区
            // uint32_t we_depot_overlap_point : 1;                    // bit20: 己方重叠补给区
            // uint32_t we_large_resource_island_gain_point : 1;       // bit21: 己方大资源岛（装配增益点）
            // uint32_t opposing_large_resource_island_gain_point : 1; // bit22: 对方大资源岛（装配增益点）
            // uint32_t central_gain_point : 1;                        // bit23: 中心增益点（仅RMUL适用）
            // uint32_t enemy_fortress_gain_points : 1;                // bit24: 对方堡垒增益点
            // uint32_t enemy_outpost_gain_points : 1;                 // bit25: 对方前哨站增益点

            // uint32_t we_tunnel_keystone_low : 1;                    // bit29: 己方隧道-梯形高地低处
            // uint32_t we_tunnel_keystone_mid : 1;                    // bit30: 己方隧道-梯形高地中间
            // uint32_t we_tunnel_keystone_high : 1;                   // bit31: 己方隧道-梯形高地高处
        } status_bits1;


    } rfid_info;

    // 字节偏移4，1字节：8位增益点状态位域（bit0~bit5）
    __packed union
    {
        uint16_t rfid_status_2;
        __packed struct
        {
            uint16_t enemy_tunnel_road_below : 1;    // bit0: 对方隧道-公路下方
            uint16_t enemy_tunnel_road_mid : 1;      // bit1: 对方隧道-公路中间
            uint16_t enemy_tunnel_road_above : 1;    // bit2: 对方隧道-公路上方
            uint16_t gain_tunnel_near_center_highland_enemy_trapezoid_highland_lower:1;  //bit7   敌方梯形高地处洞，低处
            uint16_t gain_tunnel_near_center_highland_enemy_trapezoid_highland_mid:1;    //bit8 敌方梯形高地处洞，低处
            uint16_t gain_tunnel_near_center_highland_enemy_trapezoid_highland_hight:1;   //bit9 敌方梯形高地处洞，低处

            uint16_t gain_tunnel_far_center_highland_enemy_trapezoid_highland_far:1;   //bit10 敌方原飞坡点靠近敌方区域
            uint16_t gain_tunnel_far_center_highland_enemy_trapezoid_highland_mid:1;   //bit11  敌方原飞坡点靠近洞
            uint16_t gain_tunnel_far_center_highland_enemy_trapezoid_highland_near:1;   //bit12 敌方原飞坡点靠近敌方
            uint16_t reserved : 7;                   // bit6~7: 保留位
        } status2_bits;
    } rfid_info2;
} rfid_status_t;

/** 0x020A
 *  飞镖选手端指令数据，飞镖闸门上线后固定 3Hz 频率发送
 *  服务器→己方飞镖机器人  */
typedef __packed struct
{

    //    当前飞镖发射站的状态：
    //    1：关闭
    //    2：正在开启或者关闭中
    //    0：已经开启
    uint8_t dart_launch_opening_status;
    uint8_t reserved;
    uint16_t target_change_time;
    uint16_t latest_launch_cmd_time;
} dart_client_cmd_t;

/** 0x020B
 *  己方地面机器人位置数据，固定 1Hz 频率发送
 *  服务器→己方哨兵机器人  */
typedef __packed struct
{
    float we_heavyengineer_x; //我方重装机器人x轴坐标
    float we_heavyengineer_y;  //我方重装机器人y轴坐标
    float reserved_x;   //原工程x轴坐标
    float reserved_y;   //原工程y轴坐标，保留位
    //
    float we_standard_3_x;  //我方三号步兵x轴坐标
    float we_standard_3_y;
    float we_standard_4_x; //四号
    float we_standard_4_y;
    float reserved1;
    float reserved2;
} ground_robot_position_t;

/** 0x020C
 *  雷达标记进度数据，固定 1Hz 频率发送
 *  服务器→己方雷达机器人
 */
typedef __packed struct
{
    // 字节偏移0，2字节：16位标记进度位域（bit0~bit15）
    __packed union
    {
        uint16_t mark_progress; // 整体读取
        __packed struct
        {
            uint16_t enemy_heavyengineer_vulnerable : 1;         // bit0: 对方1号重装易伤（标记进度≥100为1，<100为0）
            uint16_t reserve1 : 1;     // bit1:
            uint16_t enemy_infantry3_vulnerable : 1;    // bit2: 对方3号步兵易伤
            uint16_t enemy_infantry4_vulnerable : 1;    // bit3: 对方4号步兵易伤
            uint16_t reserve2 : 1;        // bit4: 保留
            uint16_t enemy_sentry_vulnerable : 1;       // bit5: 对方哨兵易伤
            //
            uint16_t we_heavyengineer_special_mark : 1;         // bit6: 己方1号重装特殊标识（≥50为1，<50为0）
            uint16_t we_special_mark_reserved1 : 1;     // bit7  保留位
            uint16_t we_infantry3_special_mark : 1;    // bit8: 己方3号步兵特殊标识
            uint16_t we_infantry4_special_mark : 1;    // bit9: 己方4号步兵特殊标识
            uint16_t we_special_mark_reserved2 : 1;    // bit10: 保留位
            uint16_t we_sentry_special_mark : 1;       // bit11: 己方哨兵特殊标识
            uint16_t reserced3:4;
        } mark_bits;
    } mark_info;
} radar_mark_data_t;

/** 0x020D
 *  哨兵自主决策信息同步，固定以1Hz频率发送
 *  服务器→己方哨兵机器人
 */
typedef __packed struct
{
    // 字节偏移0，4字节：32位哨兵核心信息（bit0~bit31）
    __packed union
    {
        uint32_t sentry_core_info; // sentry_info 整体4字节读取（用于校验/传输）
        __packed struct
        {
            uint32_t sentry_exchange_shoot_num : 11;     // bit0-10：非远程兑换的发弹量
            uint32_t sentry_exchange_shoot_time : 4;     // bit11-14：远程兑换发弹次数
            uint32_t sentry_exchange_HP_time : 4;        // bit15-18：远程兑换血量次数
            uint32_t sentry_if_free_revive : 1;          // bit19：可确认免费复活（1=是）
            uint32_t sentry_if_instant_revive : 1;       // bit20：可兑换立即复活（1=是）
            uint32_t sentry_instant_revive_economy : 10; // bit21-30：立即复活所需金币
            uint32_t reserved_core : 1;                  // bit31：保留位
        } core_bits;
    } core_info;

    // 字节偏移4，2字节：16位哨兵状态信息（bit0~bit15）
    __packed union
    {
        uint16_t sentry_state_info; //sentry_info_2 整体2字节读取（用于校验/传输）
        __packed struct
        {
            uint16_t sentry_if_out_fight : 1;          // bit0：脱战状态（1=脱战）
            uint16_t we_17mm_remain_exchange_num : 11; // bit1-11：17mm发弹剩余可兑换数
            uint16_t sentry_posture : 2;               // bit12-13：姿态（1=进攻/2=防御/3=移动）
            uint16_t energy_mechanism_activatable : 1; // bit14：能量机关可激活（1=可激活）
            uint16_t centry_if_in_enhance_state : 1;   // bit15：是否处于强化姿态
        } state_bits;
    } state_info;

    // 字节偏移6，8字节：64位姿态时长信息 sentry_info_3(uint64_t)
    __packed union
    {
        uint64_t sentry_duration_info; // sentry_info_3 整体8字节读取（用于校验/传输）
        __packed struct
        {
            uint64_t normal_attack_duration    : 8;  // bit0-7：进攻姿态弱化前剩余时长(s)
            uint64_t normal_defense_duration   : 8;  // bit8-15：防御姿态弱化前剩余时长(s)
            uint64_t normal_move_duration      : 8;  // bit16-23：移动姿态弱化前剩余时长(s)
            uint64_t reserved_low_32           : 8;  // bit24-31：低32位保留
            uint64_t enhance_attack_duration   : 8;  // bit32-39：强化进攻姿态剩余时长(s)
            uint64_t enhance_defense_duration  : 8;  // bit40-47：强化防御姿态剩余时长(s)
            uint64_t enhance_move_duration     : 8;  // bit48-55：强化移动姿态剩余时长(s)
            uint64_t reserved_high_64          : 8;  // bit56-63：高64位保留
        } duration_bits;
    } duration_info;

} sentry_info_t;

/** 0x020E
 *  雷达自主决策信息同步，固定以1Hz 频率发送
 *  服务器→己方雷达机器人  */
typedef __packed struct
{
    // bit 0-1：雷达拥有触发双倍易伤的机会（0~2）
    uint8_t trigger_double_vulnerability : 2;
    // bit 2：对方是否正在被触发双倍易伤（0=否/1=是）
    uint8_t if_opposing_trigger_double_vulnerability : 1;
    // bit 3-4：己方加密等级（开局1，最高3）
    uint8_t own_encryption_level : 2;
    // bit 5：当前是否可以修改密钥（1=可修改）
    uint8_t if_can_modify_key : 1;
    // bit 6-7：保留位
    uint8_t reserve : 2;
    //装甲板加固
     __packed union
    {
        uint8_t radar_armor_enhance_info; // radar_info2 整体8字节读取（用于校验/传输）
        __packed struct
        {
            uint8_t if_have_enhanced_area    : 1;  // bit0 当前是否存在生效中的装甲加固区域：0 为不存在，1 为存在
            uint8_t radar_remain_enhance_chance   : 3;  // bit8-15：：雷达当前剩余装甲加固机会数
            uint8_t armor_reserved :4 ;
        } armor_bits;
    } armor_enhance_info;

    uint16_t fortify_center_x;  //当前生效的圆形加固区域圆心 x 坐标
    uint16_t fortify_center_y;  //当前生效的圆形加固区域圆心 x 坐标
    uint16_t fortify_radius;  //当前生效的圆形加固区域圆形半径
} radar_info_t;

// 机器人交互数据通过常规链路发送，其数据段包含一个统一的数据段头结构。数据段头结构包括内容 ID、
// 发送者和接收者的 ID、内容数据段。机器人交互数据包的总长不超过 127 个字节，减去 frame_header、
// cmd_id 和 frame_tail 的 9 个字节以及数据段头结构的 6 个字节，故机器人交互数据的内容数据段最大
// 为 112 个字节。
// 每 1000 毫秒，英雄、工程、步兵、空中机器人、飞镖能够接收数据的上限为 3720 字节，雷达和哨兵机器
// 人能够接收数据的上限为 5120 字节。
// 由于存在多个内容 ID，但整个 cmd_id 上行频率最大为 30Hz，请合理安排带宽。
/** 0x0301
 *  机器人交互数据，发送方触发发送，频率上限为 10Hz  */
typedef __packed struct
{
    uint16_t data_cmd_id;
    uint16_t sender_ID;
    uint16_t receiver_ID;
    uint8_t data[];
} robot_interaction_data_t;
//27赛季已删
/** 0x0302
 *  自定义控制器与机器人交互数据，发送方触发发送，频率上限为 30Hz
 *  自定义控制器→选手端图传连接的机器人  */
typedef __packed struct
{
    uint8_t data[30];
} custom_robot_data_t;

/** 0x0303
 *  选手端小地图交互数据，选手端触发发送
 *  选手端点击→服务器→发送方选择的己方机器人  */
typedef __packed struct
{
    float target_position_x; //选手端发送的目标位置x坐标
    float target_position_y;  //选手端发送的目标位置y坐标
    uint8_t cmd_keyboard;    //云台手按下的键值，没按下是0
    uint8_t target_robot_ID;
    uint16_t cmd_source;
} map_command_t;

/** 0x0305
 *  选手端小地图接收雷达数据，频率上限为 5Hz
 *  雷达→服务器→己方所有选手端  */
typedef __packed struct
{
    //对方机器人位置
    uint16_t opponent_heavyengineer_position_x;
    uint16_t opponent_heavyengineer_position_y;
    uint16_t reserved1;
    uint16_t reserved2;
    uint16_t opponent_infantry_3_position_x;
    uint16_t opponent_infantry_3_position_y;
    uint16_t opponent_infantry_4_position_x;
    uint16_t opponent_infantry_4_position_y;
    uint16_t reserved3;
    uint16_t reserved4;
    uint16_t opponent_sntry_position_x;
    uint16_t opponent_sentry_position_y;

		//己方机器人位置
    uint16_t ally_heavy_position_x;
    uint16_t ally_heavy_position_y;
    uint16_t reserved5;
    uint16_t reserved6;
    uint16_t ally_infantry_3_position_x;
    uint16_t ally_infantry_3_position_y;
    uint16_t ally_infantry_4_position_x;
    uint16_t ally_infantry_4_position_y;

	uint16_t reserved7;
	uint16_t rederved8;
    uint16_t ally_sentry_position_x;
    uint16_t ally_sentry_position_y;

} map_robot_data_t;
//自定义控制器已被排除出图传链路，不走裁判系统27赛季无用
/** 0x0306
 *  自定义控制器与选手端交互数据，发送方触发发送，频率上限为 30Hz
 *  自定义控制器→选手端  */
typedef __packed struct
{

    // 键盘键值：
    //  bit 0-7：按键 1 键值
    //  bit 8-15：按键 2 键值
    uint8_t key1_value;
    uint8_t key2_value;

    uint16_t x_position : 12;
    uint16_t mouse_left : 4;
    uint16_t y_position : 12;
    uint16_t mouse_right : 4;
    uint16_t reserved;
} custom_client_data_t;

/** 0x0307
 *  选手端小地图接收哨兵数据，频率上限为 1Hz
 *  哨兵→己方云台手选手端  */
typedef __packed struct
{
    uint8_t intention;//1：到目标点攻击 2：到目标点防守 3：移动到目标点
    uint16_t start_position_x;  //发送时当前哨兵的x轴坐标。单位： dm
    uint16_t start_position_y;  //发送时当前哨兵的y坐标
    int8_t delta_x[49]; //目标值点位相对于当前点位增量，x
    int8_t delta_y[49];
    uint16_t sender_id;
} map_data_t;

/** 0x0308
 *  选手端小地图接收机器人数据，频率上限为 3Hz
 *  己方机器人→己方选手端  */
typedef __packed struct
{
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[30];
} custom_info_t;
//同样，没了
/** 0x0309
 *  自定义控制器接收机器人数据，频率上限为 10Hz
 *  己方机器人→对应操作手选手端连接的自定义控制器 自定义数据  */
typedef __packed struct
{
    uint8_t data[30];

} robot_custom_data_t;

/** 0x0310
 *  机器人发送给自定义终端的数据，频率上限为 50Hz
 *  己方机器人 → 图传链路 → 对应操作手选手端连接的自定义客户端*/
typedef __packed struct
{
    uint8_t data[300]; // 字节偏移0-299：300字节自定义数据区
} robot_custom_data_2_t;

/** 0x0311
 *  自定义终端发送给机器人的自定义指令，频率上限为 75Hz
 *  对应操作手选手端连接的自定义客户端 → 图传链路 → 己方机器人 */
typedef __packed struct
{
    uint8_t data[60]; // 字节偏移0-59：60字节自定义指令区，可承载操作指令、参数配置等自定义数据
} robot_custom_data_3_t;
//雷达接收 10HZ
/** 0x0A01
 *  对方机器人的位置坐标，频率上限为 10Hz
 *  信号发射源 → 雷达（雷达无线链路） */
typedef __packed struct
{
    uint16_t enemy_heavy_engineer_x;      // 字节偏移0-1：对方重装机器人位置x轴坐标，单位：cm
    uint16_t enemy_heavy_engineer_y;      // 字节偏移2-3：对方重装机器人位置y轴坐标，单位：cm
    uint16_t reserved1;  // 字节偏移4-5：保留位
    uint16_t reserved2;  // 字节偏移6-7：保留位
    uint16_t enemy_infantry3_x; // 字节偏移8-9：对方3号步兵机器人位置x轴坐标，单位：cm
    uint16_t enemy_infantry3_y; // 字节偏移10-11：对方3号步兵机器人位置y轴坐标，单位：cm
    uint16_t enemy_infantry4_x; // 字节偏移12-13：对方4号步兵机器人位置x轴坐标，单位：cm
    uint16_t enemy_infantry4_y; // 字节偏移14-15：对方4号步兵机器人位置y轴坐标，单位：cm
    uint16_t reserved3;       // 字节偏移16-17：保留位
    uint16_t reserved4;       // 字节偏移18-19：保留位
    uint16_t enemy_sentry_x;    // 字节偏移20-21：对方哨兵机器人位置x轴坐标，单位：cm
    uint16_t enemy_sentry_y;    // 字节偏移22-23：对方哨兵机器人位置y轴坐标，单位：cm
} enemy_robot_position_t;

/** 0x0A02
 *  对方机器人的血量信息，频率上限为 10Hz
 *  信号发射源 → 雷达（雷达无线链路）
 */
typedef __packed struct
{
    uint16_t enemy_heavyengineer_hp;     // 字节偏移0-1：对方1号重装机器人血量（未上场/被罚下时为0）
    uint16_t reserved1; // 保留位
    uint16_t enemy_infantry3_hp; // 字节偏移4-5：对方3号步兵机器人血量
    uint16_t enemy_infantry4_hp; // 字节偏移6-7：对方4号步兵机器人血量
    uint16_t reserved2;          // 字节偏移8-9：保留位
    uint16_t enemy_sentry7_hp;   // 字节偏移10-11：对方7号哨兵机器人血量
} enemy_robot_hp_t;

/** 0x0A03
 *  对方机器人的剩余发弹量信息，频率上限为 10Hz
 *  信号发射源 → 雷达（雷达无线链路）
 */
typedef __packed struct
{
    uint16_t enemy_heavy1_ammo;     // 字节偏移0-1：对方1号重装机器人允许发弹量
    uint16_t enemy_infantry3_ammo; // 字节偏移2-3：对方3号步兵机器人允许发弹量（含堡垒提供的储备允许发弹量）
    uint16_t enemy_infantry4_ammo; // 字节偏移4-5：对方4号步兵机器人允许发弹量
    uint16_t reserved;      // 保留位
    uint16_t enemy_sentry7_ammo;   // 字节偏移8-9：对方7号哨兵机器人允许发弹量
} enemy_robot_ammo_t;

/** 0x0A04
 *  对方资源与场地状态数据，用于己方感知对方金币储备与场地控制权
 *  服务器→己方机器人（雷达无线链路传输）
 */
typedef __packed struct enemy_resource_field_struct
{
    uint16_t enemy_remaining_coins; // 0-1：对方剩余金币数
    uint16_t enemy_total_coins;     // 2-3：对方累计总金币数

    // 字节偏移4-7（4字节）：场地增益点占领状态位域
    __packed union
    {
        uint32_t field_status1; // 整体位域容器
        __packed struct
        {
            uint32_t enemy_supply_area : 1;            // bit0：对方补给区激活状态 0：未激活，1：对方激活
            uint32_t R_fortress_gain_activated : 3;       // bit1-3 R堡垒增益点激活状态：0 为未激活；1 为对方激活；2 为己方激活；3 为双方同时激活。仅在对方控制此增益点对应阵地时发送，否则发送 4
            uint32_t B_fortress_gain_activated : 3;     // bit4~6：B堡垒增益点激活状态
            uint32_t R_base_gain_activated : 3;          // bi7-9：R 基地增益点激活状态
            uint32_t B_base_gain_activated : 3;           // bit10-12：B基地增益点激活状态

            uint32_t enemy_highet_gain_activated : 1;     // bit13：对方制高点增益激活状态（0,未激活，1=对方）
            uint32_t R_center_highland_activated : 2;          // bi14-15：R 中央高地增益点激活状态：0 为未激活；1 为对方激活；2 己方激活。仅在对方控制此增益点对应阵地时发送，否则发送 3，下同
            uint32_t B_center_highland_activated : 2;           // bit16-17：B 中央高地增益点激活状态

            uint32_t R_outpost_gain_activated : 3;          // bi18-20：R 前哨增益点激活状态：0 为未激活；1 为对方激活；2 为己方激活；3 为双方同时激活。仅在对方控制此增益点对应阵地时发送，否则发送 4
            uint32_t B_outpost_gain_activated :3;           // bit21-23：B 前哨增益点激活状态
            //
            uint32_t reserve : 8;                     // bit16-31：保留位
        } status_bits;
    } field_info1;
     __packed union
    {
        uint32_t field_status2; // 整体位域容器
        __packed struct
        {
            uint32_t enemy_gain_center_highland_above :1; //bit 0  敌方高地二级台阶
            uint32_t we_gain_center_highland_above :1;   //bit 1 我方高地二级台阶
            uint32_t enemy_gain_road_above:1;   //bit2  对方公路一级台阶
            uint32_t we_gain_road_avove:1;    //bit3 我方公路一级台阶
            uint32_t enemy_gain_tunnel_near_road_below:1; //bit4 过洞增益：敌方方公路区洞，低处
            uint32_t enemy_gain_tunnel_near_road_mid:1;   //bit5 过洞增益：敌方方公路区洞，洞中
            uint32_t enemy_gain_tunnel_near_road_above:1; //bit6 过洞增益：敌方方公路区洞，高处，已过
            uint32_t gain_tunnel_near_center_highland_enemy_trapezoid_highland_lower:1;  //bit7 过洞增益：敌方梯形高地处，低处
            uint32_t gain_tunnel_near_center_highland_enemy_trapezoid_highland_mid:1;    //bit8  过洞增益：敌方梯形高地处，洞中
            uint32_t gain_tunnel_near_center_highland_enemy_trapezoid_highland_hight:1;   //bit9 过洞增益：敌方梯形高地处，高处

            uint32_t gain_tunnel_far_center_highland_enemy_trapezoid_highland_far:1;   //bit10 过洞增益：敌方原飞坡处，远离敌方半场
            uint32_t gain_tunnel_far_center_highland_enemy_trapezoid_highland_mid:1;   //bit11 过洞增益：敌方原飞坡处，中间
            uint32_t gain_tunnel_far_center_highland_enemy_trapezoid_highland_near:1;   //bit12 过洞增益：敌方原飞坡处，靠近敌方半场

            uint32_t we_gain_tunnel_near_road_below:1;   //bit13  过洞增益 我方公路区洞，低处
            uint32_t we_gain_tunnel_near_road_mid:1;     //bit14  过洞增益 我方公路区洞，中间处
            uint32_t we_gain_tunnel_near_road_above:1;   //bit15  过洞增益 我方公路区洞，高处

            uint32_t gain_tunnel_near_center_highland_we_trapezoid_highland_lower:1;  //bit16 过洞增益：我方梯形高地处，低处
            uint32_t gain_tunnel_near_center_highland_we_trapezoid_highland_mid:1;   //bit17  过洞增益：我方梯形高地处，洞中
            uint32_t gain_tunnel_near_center_highland_we_trapezoid_highland_hight:1;  //bit18 过洞增益：我方梯形高地处，高处，已过

            uint32_t gain_tunnel_far_center_highland_we_trapezoid_highland_far:1;   //bit19   过洞增益：原飞坡处，远离我方半场
            uint32_t gain_tunnel_far_center_highland_we_trapezoid_highland_mid:1;   //bit20   过洞增益：原飞坡处，中间，洞中
            uint32_t gain_tunnel_far_center_highland_we_trapezoid_highland_near:1;  //bit21   过洞增益：原飞坡处，靠近我方半场

            uint32_t R_outpost_front_ctrl_state:2; //bit22~23   R 前哨阵地控制状态 ：0 为对方完全控制；1 为对方临时控制；2 为对方未控制 B 基地阵地
            uint32_t B_outpost_front_ctrl_state:2;  //bit 24~25 B 前哨阵地控制状态
            uint32_t R_base_front_ctrl_state:2;  //bit26~27 B 基地阵地控制状态
            uint32_t B_base_front_ctrl_state:2;  //bit28~29 B 基地阵地控制状态
            //
            uint32_t reserve : 2;                     // bit30-31：保留位
        } status_bits1;
    } field_info2;
} enemy_resource_field_t;

/**
 * @brief 单个敌方机器人增益数据子结构体（英雄/工程/步兵/哨兵共用）
 */
typedef __packed struct
{
    uint8_t recovery_buff;      // n+0：回血增益（百分比，如10表示每秒恢复血量上限10%）
    uint16_t cooling_buff;      // n+1：射击热量冷却增益具体值（直接值，如x表示热量冷却增加x/s）
    uint8_t defence_buff;       // n+3：防御增益（百分比，如50表示50%防御增益）
    uint8_t vulnerability_buff; // n+4：负防御增益（百分比，如30表示-30%防御增益）
    uint16_t attack_buff;       // n+5：攻击增益（百分比，如50表示50%攻击增益）
} enemy_robot_buff_t;

/** 0x0A05
 *  对方机器人增益与哨兵姿态、机器人存活状态数据，用于己方评估敌方战力与战术意图
 *  服务器→己方机器人（雷达无线链路传输）
 */
typedef __packed struct
{
    enemy_robot_buff_t enemy_hero_buff;      // 0-6：对方重装机器人增益数据
    enemy_robot_buff_t reserved1;  // 7-13：保留位
    enemy_robot_buff_t enemy_infantry3_buff; // 14-20：对方3号步兵机器人增益数据
    enemy_robot_buff_t enemy_infantry4_buff; // 21-27：对方4号步兵机器人增益数据
    enemy_robot_buff_t enemy_sentry_buff;    // 28-34：对方哨兵机器人增益数据
    uint8_t enemy_sentry_posture;            // 35：对方哨兵机器人当前姿态（1=进攻/2=防御/3=移动/4=强化进攻/5=强化防御/6=强化移动）
    uint8_t enemy_hero_state;                // 36：对方重装机器人状态 0存活/1战亡/2无敌不虚弱/3无敌且虚弱，下同
    uint8_t enemy_engineer_state;            // 37：保留位
    uint8_t enemy_infantry3_state;           // 38：对方3号步兵机器人状态
    uint8_t enemy_infantry4_state;           // 39：对方4号步兵机器人状态
    uint8_t enemy_sentry_state;              // 40：对方哨兵机器人状态
    /*（坐标系：以自定义装甲模块检测面的左下角为原点 O，沿检测面水平向右为 x 轴正
    方向、竖直向上为 y 轴正方向建立的平面直角坐标系，下同)*/
    uint16_t enemy_enhanced_armor_center_x; //41~42  对方自定义装甲模块当前生效的圆形加固区域圆心 x 坐标，单位：mm
    uint16_t enemy_enhanced_armor_center_y; //43~44   对方自定义装甲模块当前生效的圆形加固区域圆心 y 坐标
    uint16_t enemy_enhanced_armor_radius; //45~46   加固半径
} enemy_robot_buff_all_t;

/** 0x0A06
 *  对方雷达ASCII标识数据，用于雷达链路的身份识别与校验
 *  服务器→己方机器人（雷达无线链路传输）
 */
typedef __packed struct
{
    uint8_t ascii_data[6];  // 字节偏移0-5：6字节ASCII编码的字母或数字字符串
} enemy_radar_ascii_info_t;

// 裁判系统数据
extern frame_header_struct_t referee_receive_header;
extern frame_header_struct_t referee_send_header;
/** 0x0001
 *  比赛状态数据，固定 3Hz 频率发送
 *  服务器→全体机器人  */
extern game_state_t game_state;
/** 0x0002
 *  比赛结果数据，比赛结束触发发送
 *  服务器→全体机器人  */
extern game_result_t game_result;
/** 0x0003
 *  机器人血量数据，固定 3Hz 频率发送
 *  服务器→全体机器人  */
extern game_robot_HP_t game_robot_HP;
/** 0x0101
 *  场地事件数据，固定 3Hz 频率发送
 *  服务器→己方全体机器人  */
extern event_data_t event_data;
/** 0x0104

 *  裁判警告数据，己方判罚/判负时触发发送
 *  服务器→被处罚方全体机器人  */
extern referee_warning_t referee_warning;
/** 0x0105
 *  飞镖发射时间数据，固定 3Hz 频率发送
 *  服务器→己方全体机器人  */
extern dart_remaining_time_t dart_remaining_time;
/** 0x0201
 *  机器人性能体系数据，固定 10Hz 频率发送
 *  主控模块→对应机器人  */
extern robot_status_t robot_status;
/** 0x0202
 *  实时功率热量数据，固定 50Hz 频率发送
 *  主控模块→对应机器人  */
extern power_heat_data_t power_heat_data;
/** 0x0203
 *  机器人位置数据，固定 10Hz 频率发送
 *  主控模块→对应机器人  */
extern robot_pos_t robot_pos;
/** 0x0204
 *  机器人增益数据，固定 3Hz 频率发送
 *  服务器→对应机器人  */
extern buff_t buff;
/** 0x0205
 *  空中支援时间数据，固定 10Hz 频率发送
 *  服务器→己方空中机器人  */
// extern air_support_data_t air_support_data;
/** 0x0206
 *  伤害状态数据，伤害发生后发送
 *  主控模块→对应机器人  */
extern hurt_data_t hurt_data;
extern uint8_t if_refresh; // TODO
/** 0x0207
 *  实时射击数据，弹丸发射后发送
 *  主控模块→对应机器人  */
extern shoot_data_t shoot_data;
/** 0x0208
 *  允许发弹量，固定 10Hz 频率发送
 *  服务器→己方英雄、步兵、哨兵、空中机器人  */
extern projectile_allowance_t projectile_allowance;
/** 0x0209
 *  机器人 RFID 状态，固定 3Hz 频率发送
 *  服务器→己方装有 RFID 模块的机器人  */
extern rfid_status_t rfid_status;
/** 0x020A
 *  飞镖选手端指令数据，飞镖闸门上线后固定 10Hz 频率发送
 *  服务器→己方飞镖机器人  */
extern dart_client_cmd_t dart_client_cmd;
/** 0x020B
 *  地面机器人位置数据，固定 1Hz 频率发送
 *  服务器→己方哨兵机器人  */
extern ground_robot_position_t ground_robot_position;
/** 0x020C
 *  雷达标记进度数据，固定 1Hz 频率发送
 *  服务器→己方雷达机器人  */
extern radar_mark_data_t radar_mark_data;
/** 0x020D
 *  哨兵自主决策信息同步，固定以1Hz 频率发送
 *  服务器→己方哨兵机器人  */
extern sentry_info_t sentry_info;
/** 0x020E
 *  雷达自主决策信息同步，固定以1Hz 频率发送
 *  服务器→己方雷达机器人  */
extern radar_info_t radar_info;
/** 0x0301
 *  机器人交互数据，发送方触发发送，频率上限为 10Hz  */
extern robot_interaction_data_t robot_interaction_data;
/** 0x0302
 *  自定义控制器与机器人交互数据，发送方触发发送，频率上限为 30Hz
 *  自定义控制器→选手端图传连接的机器人  */
extern custom_robot_data_t custom_robot_data;
/** 0x0303
 *  选手端小地图交互数据，选手端触发发送
 *  选手端点击→服务器→发送方选择的己方机器人  */
extern map_command_t map_command;
/** 0x0305
 *  选手端小地图接收雷达数据，频率上限为 10Hz
 *  雷达→服务器→己方所有选手端  */
extern map_robot_data_t map_robot_data;
/** 0x0306
 *  自定义控制器与选手端交互数据，发送方触发发送，频率上限为 30Hz
 *  自定义控制器→选手端  */
extern custom_client_data_t custom_client_data;
/** 0x0307
 *  选手端小地图接收哨兵数据，频率上限为 1Hz
 *  哨兵/半自动控制机器人→对应操作手选手端  */
extern map_data_t map_data;
/** 0x0308
 *  选手端小地图接收机器人数据，频率上限为 3Hz
 *  己方机器人→己方选手端  */
extern custom_info_t custom_info;
/** 0x0309
 *  自定义控制器接收机器人数据，频率上限为 10Hz
 *  己方机器人→对应操作手选手端连接的自定义控制器  */

 /** 0x0310（机器人端）
 *  机器人→自定义客户端的自定义数据（图传链路),频率上限为 50Hz
 *  机器人向自定义客户端发送最大300字节的自定义信息
 */
 extern robot_custom_data_2_t  robot_custom_data_2;
 /** 0x0311
 *  自定义客户端→机器人的自定义指令（图传链路）,频率上限为 75Hz
 *  自定义客户端向机器人下发最大30字节的自定义控制指令
 */
extern robot_custom_data_3_t robot_custom_data_3;

/** 0x0A01
 *  对方机器人位置数据，用于己方感知敌方坐标
 *  服务器→己方机器人（通常通过雷达无线链路传输）
 */
extern enemy_robot_position_t enemy_robot_position;
/** 0x0A02
 *  对方机器人血量数据，用于己方评估敌方战力状态
 *  服务器→己方机器人（雷达无线链路传输）
 */
extern enemy_robot_hp_t enemy_robot_hp;
/** 0x0A03
 *  对方机器人允许发弹量数据，用于己方预判敌方攻击强度
 *  服务器→己方机器人（雷达无线链路传输）
 */
extern enemy_robot_ammo_t enemy_robot_ammo;
/** 0x0A04
 *  对方资源与场地状态数据，用于己方感知对方金币储备与场地控制权
 *  服务器→己方机器人（雷达无线链路传输）
 */
extern enemy_resource_field_t enemy_resource_field;
/** 0x0A05
 *  对方机器人增益与哨兵姿态数据，用于己方评估敌方战力与战术意图
 *  服务器→己方机器人（雷达无线链路传输）
 */
extern enemy_robot_buff_all_t enemy_robot_buff_all;
/** 0x0A06
 *  对方雷达ASCII标识数据，用于雷达链路的身份识别与校验
 *  服务器→己方机器人（雷达无线链路传输）
 */
extern custom_info_t custom_info;

extern void init_referee_struct_data(void);
extern void referee_data_solve(uint8_t *frame);

extern void get_chassis_power_and_buffer(fp32 *power, fp32 *buffer);

extern uint8_t get_robot_id(void);

extern void get_shoot_heat0_limit_and_heat0(uint16_t *heat0_limit, uint16_t *heat0);
extern void get_shoot_heat1_limit_and_heat1(uint16_t *heat1_limit, uint16_t *heat1);
#endif
