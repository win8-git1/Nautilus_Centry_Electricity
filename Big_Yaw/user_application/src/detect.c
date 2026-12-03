/*
 * _______________#########_______________________
 * ______________############_____________________
 * ______________#############____________________
 * _____________##__###########___________________
 * ____________###__######_#####__________________
 * ____________###_#######___####_________________
 * ___________###__##########_####________________
 * __________####__###########_####_______________
 * ________#####___###########__#####_____________
 * _______######___###_########___#####___________
 * _______#####___###___########___######_________
 * ______######___###__###########___######_______
 * _____######___####_##############__######______
 * ____#######__#####################_#######_____
 * ____#######__##############################____
 * ___#######__######_#################_#######___
 * ___#######__######_######_#########___######___
 * ___#######____##__######___######_____######___
 * ___#######________######____#####_____#####____
 * ____######________#####_____#####_____####_____
 * _____#####________####______#####_____###______
 * ______#####______;###________###______#________
 * ________##_______####________####______________
 */
/*
 *   佛曰:  
 *        写字楼里写字间，写字间里程序员；  
 *        程序人员写程序，又拿程序换酒钱。  
 *        酒醒只在网上坐，酒醉还来网下眠；  
 *        酒醉酒醒日复日，网上网下年复年。  
 *        但愿老死电脑间，不愿鞠躬老板前；  
 *        奔驰宝马贵者趣，公交自行程序员。  
 *        别人笑我忒疯癫，我笑自己命太贱；  
 *        不见满街漂亮妹，哪个归得程序员？
 */


/*
使用：使用者只需在头文件的设备列表中添加对应的设备，在函数detect_init中添加对应的数据，在需要使用的设备中使用函数communication_frame_rate_update
更新通信帧率即可

注意：此代码不兼容while1死循环，函数detect_init中的max_offline_frame_rate为最大失联帧率，需要自己测试
*/
//#include "chassis_ctrl.h"
#include "detect.h"

#include "cmsis_os2.h"

#include "stdio.h"

#include "freertos.h"

#include "task.h"


//#include "big_yaw_ctrl.h"
/**
  * @brief          init
  * @param[in]      none
  * @retval         none
  */
static void detect_init(void);


toe_offline_t toe_offline[ERROR_LIST_LENGHT] = {0};
//task_detect_t task_detect[TASK_LIST_LENTH]={
//.what_task=
//
//
//
//};
#if INCLUDE_uxTaskGetStackHighWaterMark
	uint32_t detect_task_stack;
#endif


//void Task_Init(void)
//{
//	for(int i=0;i<TASK_LIST_LENTH;i++)
//	{
//		task_detect[i].what_task=
//	}
//}
/**
  * @brief          init
  * @param[in]      none
  * @retval         none
  */
static void detect_init(void)
{
    uint8_t i = 0;
    uint16_t max_offline_frame_rate[ERROR_LIST_LENGHT] =
    {
        DBUS_MAX_OFFLINE_FRAME_RATE,//遥控器
        BOARD_TO_BOARD_MAX_OFFLINE_FRAME_RATE,
		//
        CHASSIS_MOTOR_1_MAX_OFFLINE_FRAME_RATE,
        CHASSIS_MOTOR_2_MAX_OFFLINE_FRAME_RATE, // chassis_motor2
        CHASSIS_MOTOR_3_MAX_OFFLINE_FRAME_RATE, // chassis_motor3
        CHASSIS_MOTOR_4_MAX_OFFLINE_FRAME_RATE, // chassis_motor4

		CHASSIS_STEER_MOTOR_1_MAX_OFFLINE_FRAME_RATE  ,
		CHASSIS_STEER_MOTOR_2_MAX_OFFLINE_FRAME_RATE    ,
		CHASSIS_STEER_MOTOR_3_MAX_OFFLINE_FRAME_RATE    ,
		CHASSIS_STEER_MOTOR_4_MAX_OFFLINE_FRAME_RATE    ,
		//

        BIG_YAW_MAX_OFFLINE_FRAME_RATE,             // yaw
        NAVIGATION_MAX_OFFLINE_FRAME_RATE,           // 导航
    };
    for (i = 0; i < ERROR_LIST_LENGHT; i++)
    {
        toe_offline[i].offline_frame_rate = 300;
        toe_offline[i].max_offline_frame_rate = max_offline_frame_rate[i];
        toe_offline[i].communication_state = COMMUNICATION_NONE;
        toe_offline[i].toe_offline_data_handle_f = NULL;
        toe_offline[i].toe_unable_f = NULL;
        toe_offline[i].toe_connect_soft_restart_f = NULL;
    }

    //toe_offline[VISION_TOE].toe_offline_data_handle_f = vision_offline_data_handle;
  //toe_offline[DBUS_TOE].toe_offline_data_handle_f = &RC_offline_handle;
    // toe_offline[DBUS_TOE].toe_unable_f = slove_RC_lost;
   // toe_offline[DBUS_TOE].toe_connect_soft_restart_f = &RC_connect_soft_restart;
}

/**
  * @brief          detect task
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
void Start_Detect_Task(void  *argument)
{
  // 记录当前时间
  portTickType task_currentTime;

  // 转化时间ms为系统节拍数
  const portTickType detect_task_cycle = pdMS_TO_TICKS(5UL);

  detect_init();
  vTaskDelay(DETECT_CONTROL_TIME);

  task_currentTime = xTaskGetTickCount();
   while (1)
   {
	uint8_t i = 0;
	for (i = 0; i < ERROR_LIST_LENGHT; i++)
	{
		toe_offline[i].offline_frame_rate++;
		if (toe_offline[i].offline_frame_rate > toe_offline[i].max_offline_frame_rate)
		{
			toe_offline[i].communication_state = COMMUNICATION_NONE;
			toe_offline[i].offline_frame_rate = toe_offline[i].max_offline_frame_rate;
			if (toe_offline[i].toe_offline_data_handle_f != NULL)
			{
				toe_offline[i].toe_offline_data_handle_f();
			}
		}
		else
		{
			toe_offline[i].communication_state = COMMUNICATION_NORMAL;
		}
	}

	vTaskDelay(1);
	#if INCLUDE_uxTaskGetStackHighWaterMark
	for(int j=0;j<TASK_LIST_LENTH;j++)
	{
	//	task_detect[j].task_stack_remain_word=uxTaskGetStackHighWaterMark(task_detect[j].what_task)   ;
	}
	detect_task_stack = uxTaskGetStackHighWaterMark(NULL);
	#endif
   }
}

/**
  * @brief          get toe error status
  * @param[in]      toe: table of equipment
  * @retval         true (eror) or false (no error)
  */
bool toe_is_error(uint8_t toe)
{
    if (COMMUNICATION_NONE == toe_offline[toe].communication_state)
    {
        return true;
    }
    else
    {
        return false;
    }
}


/**
  * @brief          communication_frame_rate_update
  * @param[in]      toe: table of equipment
  * @retval         none
  */
/**
  * @brief          通信帧率更新
  * @param[in]      toe:设备序号
  * @retval         none
  */
void communication_frame_rate_update(uint8_t toe)
{
    toe_offline[toe].offline_frame_rate = 0;
}

