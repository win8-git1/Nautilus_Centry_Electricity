#include "dm_02_rc_control.h"
#include "main.h"
#include "detect.h"
//#include "system.h"
#define HAL_RC 0
//#undef HAL_RC
/*
H7内存分区的首地址 我记不住，也没必要记住，这里写下来，使用时方便对照
//频率高，DMA不能访问
//正常定义是结构体一般在这里面
TCM : 紧密耦合内存
	ITCM   (指令)  : 0x0000 0000    大小 64kb
	DTCM  （数据） : 0x2000 0000    大小 128kb
//频率低   DMA能访问 DMA要搬运的数组一般定义在这里面
SRAM 
    AXI_SRAM  大小：128Kbytes 起始地址：0x2400 0000
    SRAM1     大小  16Kbytes  起始地址： 0x3000 0000 
	SRAM2     大小  16Kbytes 起始地址：0x3000 4000
	SRAM4     大小  16Kbytes，起始地址为0x3800 0000,
*/
/*
*
DMA自动把数据把内存中的数据跟外界进行交互，debug看到的是cpu实际读取的数据
*
*/
extern UART_HandleTypeDef huart5;
extern DMA_HandleTypeDef hdma_uart5_rx;
__attribute__ ((section(".RAM_D1"), aligned(32))) uint8_t rx_buf_1[SBUS_RX_BUF];
__attribute__ ((section(".RAM_D1"), aligned(32))) uint8_t rx_buf_2[SBUS_RX_BUF];
//__attribute__ ((section(".AXI_SRAM")))
//__attribute__ ((section(".RW_IRAM2"))) int tese;
 rc_ctrl_t rc_ctrl;
void dm_02_remote_control_init(void)
{
	#if HAL_RC
    HAL_Double_Buffer_Init(&huart5,rx_buf_1,rx_buf_2,SBUS_RX_BUF);
	#else
	Double_Buffer_Init(&huart5,rx_buf_1,rx_buf_2,SBUS_RX_BUF);
	#endif
}
//int ppp=0;
int ll=0;
void UART5_RX_Handler(void)
{
	static uint16_t this_time_cnt_number=0;
	//__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE)
	if(__HAL_UART_GET_FLAG(&huart5,UART_FLAG_IDLE))
	{
		/*DMA的控制寄存器： DMA_SxCR_CT位z在双缓冲模式下，DMA_SxCR_CT为1时，调用缓冲区2
		DMA_SxCR_CT为0时，调用缓冲区1
		*/
		communication_frame_rate_update(BOARD_TO_BOARD_TOE);
		if((((DMA_Stream_TypeDef *)huart5.hdmarx->Instance)->CR & DMA_SxCR_CT)==RESET)
		{
			//HAL_UART_AbortReceive();
			__HAL_DMA_DISABLE(huart5.hdmarx);
				//	ppp++;
			((DMA_Stream_TypeDef *)huart5.hdmarx->Instance)->CR |=DMA_SxCR_CT;
			//记录当次数据长度
			this_time_cnt_number=SBUS_RX_BUF-((DMA_Stream_TypeDef *)huart5.hdmarx->Instance)->NDTR;
			//重新设定数据长度
			//__HAL_DMA_SET_COUNTER(huart5.hdmarx,SBUS_RX_BUF);
			((DMA_Stream_TypeDef *)huart5.hdmarx->Instance)->NDTR=SBUS_RX_BUF;
			__HAL_DMA_ENABLE(huart5.hdmarx);
			if(this_time_cnt_number==RC_FRAME_LENGTH)
			{
				ll++;
				SCB_InvalidateDCache_by_Addr((uint8_t*)rx_buf_1, SBUS_RX_BUF);
				sbus_to_buf(&rc_ctrl,rx_buf_1);
			}
		}
		else 
		{
			//HAL_UART_AbortReceive();
			__HAL_DMA_DISABLE(huart5.hdmarx);
			((DMA_Stream_TypeDef *)huart5.hdmarx->Instance)->CR &=(~DMA_SxCR_CT);
			//记录当次数据长度
			this_time_cnt_number=SBUS_RX_BUF-((DMA_Stream_TypeDef *)huart5.hdmarx->Instance)->NDTR;
			//重新设定数据长度
			//__HAL_DMA_SET_COUNTER(huart5.hdmarx,SBUS_RX_BUF);
			((DMA_Stream_TypeDef *)huart5.hdmarx->Instance)->NDTR=SBUS_RX_BUF;
			__HAL_DMA_ENABLE(huart5.hdmarx);
			if(this_time_cnt_number==RC_FRAME_LENGTH)
			{
				
				SCB_InvalidateDCache_by_Addr((uint8_t *)rx_buf_2, SBUS_RX_BUF);
			    sbus_to_buf(&rc_ctrl,rx_buf_2);
			}
		}
	}
}
int fcs=0;
void sbus_to_buf(rc_ctrl_t *rc_rx_message, uint8_t * sbus_buf)
{
//	if(rx_data==NULL)
//	{
//		return;
//	}
//	rc_rx_message->rc.ch[0]=(rx_data[0] |(rx_data[1]<<8))&0x07ff;
//	rc_rx_message->rc.ch[1]=((rx_data[1]>>3)|(rx_data[2]<<5))&0x07ff;
//	rc_rx_message->rc.ch[2]=(((rx_data[2]>>6)|(rx_data[3]<<2))|rx_data[4]<<10) &0x07ff;
//	rc_rx_message->rc.ch[3]=((rx_data[4]>>1) | (rx_data[5]<<7))&0x07ff;
//	rc_rx_message->rc.s[0]=(rx_data[5]>>4)&0x03;
//	rc_rx_message->rc.s[0]=(rx_data[5]>>6)&0x03;
	 if (sbus_buf == NULL )
    {
        return;
    }
	fcs++;
    rc_rx_message->rc.ch[0]= (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;        //!< Channel 0
    rc_rx_message->rc.ch[1]= ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff; //!< Channel 1
    rc_rx_message->rc.ch[2] = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) |          //!< Channel 2
                         (sbus_buf[4] << 10)) &0x07ff;
    rc_rx_message->rc.ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff; //!< Channel 3
    rc_rx_message->rc.s_r = ((sbus_buf[5] >> 4) & 0x0003);                  //!< Switch left
    rc_rx_message->rc.s_l = ((sbus_buf[5] >> 4) & 0x000C) >> 2;                       //!< Switch right
    rc_rx_message->rc.wheel_vel = sbus_buf[16] | (sbus_buf[17] << 8);                 //NULL
	
    rc_rx_message->mouse.v_x = sbus_buf[6] | (sbus_buf[7] << 8);                    //!< Mouse X axis
    rc_rx_message->mouse.v_y = sbus_buf[8] | (sbus_buf[9] << 8);                    //!< Mouse Y axis
    rc_rx_message->mouse.z_w = sbus_buf[10] | (sbus_buf[11] << 8);                  //!< Mouse Z axis
    rc_rx_message->mouse.press_L = sbus_buf[12];                                  //!< Mouse Left Is Press ?
    rc_rx_message->mouse.press_R = sbus_buf[13];                                  //!< Mouse Right Is Press ?
	
    rc_rx_message->keyboard.v = sbus_buf[14] | (sbus_buf[15] << 8);                    //!< KeyBoard value
	rc_rx_message->keyboard.key_W  = (sbus_buf[14] >> 0) & 0x01;
	rc_rx_message->keyboard.key_S     = (sbus_buf[14] >> 1) & 0x01;
	rc_rx_message->keyboard.key_A     = (sbus_buf[14] >> 2) & 0x01;
	rc_rx_message->keyboard.key_D     = (sbus_buf[14] >> 3) & 0x01;
	rc_rx_message->keyboard.key_Shift = (sbus_buf[14] >> 4) & 0x01;
	rc_rx_message->keyboard.key_CTRL  = (sbus_buf[14] >> 5) & 0x01;
	rc_rx_message->keyboard.key_Q     = (sbus_buf[14] >> 6) & 0x01;
	rc_rx_message->keyboard.key_E     = (sbus_buf[14] >> 7) & 0x01;
	
	rc_rx_message->keyboard.key_R    = (sbus_buf[15] >> 0) & 0x01;
	rc_rx_message->keyboard.key_F    = (sbus_buf[15] >> 1) & 0x01;
	rc_rx_message->keyboard.key_G     = (sbus_buf[15] >> 2) & 0x01;
	rc_rx_message->keyboard.key_Z     = (sbus_buf[15] >> 3) & 0x01;
	rc_rx_message->keyboard.key_X     = (sbus_buf[15] >> 4) & 0x01;
	rc_rx_message->keyboard.key_C    = (sbus_buf[15] >> 5) & 0x01;
	rc_rx_message->keyboard.key_V     = (sbus_buf[15] >> 6) & 0x01;
	rc_rx_message->keyboard.key_B     = (sbus_buf[15] >> 7) & 0x01;

	  rc_rx_message->rc.ch[0] -=RC_CH_VALUE_OFFSET;
	rc_rx_message->rc.ch[1] -=RC_CH_VALUE_OFFSET;
	rc_rx_message->rc.ch[2] -=RC_CH_VALUE_OFFSET;
	rc_rx_message->rc.ch[3] -=RC_CH_VALUE_OFFSET;
	rc_rx_message->rc.wheel_vel -=RC_CH_VALUE_OFFSET;	
	WHEEL_STATE_Ctrl();
	KEY_STATE_Ctrl(rc_rx_message);
	rc_rx_message->rc.last_s_l=rc_rx_message->rc.s_l;
	rc_rx_message->rc.last_s_r=rc_rx_message->rc.s_r;
}
int32_t WHEEL_UP_TIME=0;
int32_t WHEEL_DOWN_TIME=0;
void WHEEL_STATE_Ctrl(void)
{
	
	if ( rc_ctrl.rc.wheel_vel<-600 )
	{
		WHEEL_UP_TIME ++;
	}
	else if ( rc_ctrl.rc.wheel_vel>600)
	{
		WHEEL_DOWN_TIME ++;
	}
	
	//判断为零位
	if ( rc_ctrl.rc.wheel_vel>=-600 && rc_ctrl.rc.wheel_vel<=600 && rc_ctrl.rc.last_wheel_vel>=-600 &&  rc_ctrl.rc.last_wheel_vel<=600 )
	{
		rc_ctrl.rc.WHEEL_STATE = ZERO;
		WHEEL_DOWN_TIME = 0;
		WHEEL_UP_TIME = 0;
	}
	
	//UP--释放时判断SHORT or LONG
	if ( rc_ctrl.rc.wheel_vel>=-600 && rc_ctrl.rc.wheel_vel<=600 && rc_ctrl.rc.last_wheel_vel<-600 && WHEEL_UP_TIME<50 )
	{
		/*
		模式切换
		0：遥控器
		1：AGV
		*/
	//	mode_switch_flag= !mode_switch_flag;
		rc_ctrl.rc.WHEEL_STATE = UP_SHORT;
	}
	else if( rc_ctrl.rc.wheel_vel<-600 && WHEEL_UP_TIME>=50 )
		rc_ctrl.rc.WHEEL_STATE = UP_LONG;
	
	//DOWN--释放时判断SHORT or LONG
	if ( rc_ctrl.rc.wheel_vel>=-600 && rc_ctrl.rc.wheel_vel<=600 && rc_ctrl.rc.last_wheel_vel>600 && WHEEL_DOWN_TIME<50 )
	{
		rc_ctrl.rc.WHEEL_STATE = DOWN_SHORT;
	//	wheel_cnt =!wheel_cnt;
	}
	else if( rc_ctrl.rc.wheel_vel>600 && WHEEL_DOWN_TIME>=50 )
	{
		rc_ctrl.rc.WHEEL_STATE = DOWN_LONG;
    }
//	if(!(rc_ctrl.rc.s[1]==1))
//	{
//		BIG_YAW.big_yaw_mode_switch=RC_CTRL;
//	}
	rc_ctrl.rc.last_wheel_vel = rc_ctrl.rc.wheel_vel;
	rc_ctrl.rc.LAST_WHEEL=rc_ctrl.rc.WHEEL_STATE;
}
/**
 * @brief 鼠标左按键状态识别
 * @param 
 */
int KEY_LEFT_TIME;
void KEY_STATE_Ctrl(rc_ctrl_t * rc_ctrl)
{
	if ( rc_ctrl->mouse.press_L == 1 )
	{
		KEY_LEFT_TIME ++;
	}
	if(rc_ctrl->mouse.press_L==0 && rc_ctrl->mouse.last_press_L==0)
	{
		KEY_LEFT_TIME = 0;
		rc_ctrl->mouse .MOUSE_STATE_L = NO_PRESS;
	}
	//释放时判断SHORT or LONG
	if ( rc_ctrl->mouse.press_L==0 &&  rc_ctrl->mouse.last_press_L==1 && KEY_LEFT_TIME<20 )
	{
		rc_ctrl->mouse .MOUSE_STATE_L  = SHORT_PRESS;
	}
	else if( rc_ctrl->mouse.press_L==1 && rc_ctrl->mouse.last_press_L==1&& KEY_LEFT_TIME>=20 )
	{
		rc_ctrl->mouse .MOUSE_STATE_L = LONG_PRESS;
	}
	rc_ctrl->mouse.last_press_L = rc_ctrl->mouse.press_L;
	rc_ctrl->mouse.LAST_MOUSE_STATE_L=rc_ctrl->mouse .MOUSE_STATE_L;
}