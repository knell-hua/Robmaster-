/*!
 * @file    Define.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   定义和函数
 */

#include "Define.h"

/* CAN */
int16_t can1_send_data[4]    	= {0};
int16_t can2_send_data[4]    	= {0};
uint8_t can1_receive_data[8]    = {0};	
uint8_t can2_receive_data[8]	= {0};
CAN_RxHeaderTypeDef header;

/* 看门狗 */
WatchDog_TypeDef remote_dog;
WatchDog_TypeDef aim_dog;
WatchDog_TypeDef referee_dog;

LINE_ENUM Yaw_State = OFFLINE, Pitch_L_State = OFFLINE, Pitch_R_State = OFFLINE, Machete_State = OFFLINE,
		  Slide_Table_State = OFFLINE, Rubber_Elasticity_State = OFFLINE, Windmill_State = OFFLINE, Pressing_State = OFFLINE;

YAW_STATE_ENUM Yaw_Control_State;

/* 遥控器 */
Remote_t RC;

/* 光电感应 */
double Tick_Time_1;
double Tick_Time_2;
double Speed;
uint8_t Voltage_Level;
int8_t cnt_1 = -1;

/* 发射 */
SHOOT_STATE_ENUM Shoot_State = FINISH;
GATE_STATE_ENUM  Gate_State = CLOSED;

/* 视觉 */
LINE_ENUM Aim_State = OFFLINE, Remote_State = OFFLINE; // 视觉在线状态
Aim_Tx_info aim_tx_infostart = {0};
uint8_t     aim_rc_flag;
Aim_Rx_info aim_rx_infostart;

/* 拉力传感器 */
signed long pull_data = 0;

/* PID */
PID		 Aim_Yaw_Place_PID 	   = {.Kp = 0.3,  .Ki = 0, .Kd = 0, .limit = 20000};
PID 	 Aim_Yaw_Speed_PID     = {.Kp = 18,  .Ki = 0.3, .Kd = 0, .limit = 6000};

PID_Smis Yaw_Place_PID		   = {.Kp = 0.3,  .Ki = 0, .Kd = 0, .limit = 20000};
PID 	 Yaw_Speed_PID   	   = {.Kp = 18,  .Ki = 0.3, .Kd = 0, .limit = 6000};

PID 	 Pitch_l_Speed_PID	   = {.Kp = 5, .Ki = 0, .Kd = 0, .limit = 20000};
PID 	 Pitch_r_Speed_PID	   = {.Kp = 5, .Ki = 0, .Kd = 0, .limit = 20000};
 
PID		 Slide_Table_Speed_PID = {.Kp = 35, .Ki = 0.5, .Kd = 0, .limit = 20000};

PID      Rubber_Elasticity_PID = {.Kp = 5, .Ki = 0, .Kd = 0, .limit = 20000};

PID_Smis Windmill_Place_PID    = {.Kp = 0.4,  .Ki = 0, .Kd = 0, .limit = 1000};
PID 	 Windmill_Speed_PID    = {.Kp = 350,  .Ki = 0.25, .Kd = 0, .limit = 15000};

PID 	 Machete_Speed_PID     = {.Kp = 5,  .Ki = 0, .Kd = 0, .limit = 20000};

PID		 Pressing_Speed_PID	   = {.Kp = 5, .Ki = 0, .Kd = 0, .limit = 20000};

/* 镖架 */
float yaw_target, yaw_angle_target, yaw_angle_init, pitch_target, slide_table_target, rubber_target, windmill_target, machete_target, machete_init, pressing_target;

/* 电机数据结构体 */
M2006_TypeDef  yaw_data, pitch_l_data, pitch_r_data, rubber_elasticity_data, machete_data, pressing_data;
RM3508_TypeDef slide_table_data;
GM6020_TypeDef windmill_data;

/* 裁判系统结构体 */
RMQueue_Handle referee_queue;

// 定义2个串口缓冲区当做DMA双缓冲区
uint8_t Usart2_Referee_buffer[2][REFEREE_BUFFER_LEN];


/* 运动停止 */
void Move_Stop()
{
	/* Pitch轴 */
	PID_Control(pitch_l_data.Speed, 0, &Pitch_l_Speed_PID);
	PID_Control(pitch_r_data.Speed, 0, &Pitch_r_Speed_PID);
	
	limit(Pitch_l_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
	limit(Pitch_l_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
	
	can1_send_data[pitch_l] = (int16_t)Pitch_l_Speed_PID.pid_out;
	can1_send_data[pitch_r] = (int16_t)Pitch_r_Speed_PID.pid_out;	
	
	PID_Control(yaw_data.Speed, 0, &Yaw_Speed_PID);
	limit(Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
	can1_send_data[0] = (int16_t)Yaw_Speed_PID.pid_out;
	
	PID_Control(rubber_elasticity_data.Speed, 0, &Rubber_Elasticity_PID);
	limit(Rubber_Elasticity_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
	can2_send_data[0] = (int16_t)Rubber_Elasticity_PID.pid_out;	
	
	MotorSend(&hcan2, 0x200, can2_send_data);
}

/* 急停模式 */
void Emergency_Stop_Model(void)
{

}

/* 虚拟串口PC通信接收回调函数 */
void VCOMM_CallBack(uint8_t fun_code, uint16_t id, uint8_t *data, uint8_t len)
{
	/* 转存数据 */
	memcpy(&aim_rx_infostart, data, sizeof(Aim_Rx_info));
	aim_rc_flag = 1;	
	Feed_Dog(&aim_dog); // 喂狗
}

/* 外部中断回调函数，判断是否开舱门 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(IS_GPIO_ALL_INSTANCE(GPIOA) && GPIO_Pin == GPIO_PIN_4)
	{
		if(RC_CtrlData.rc.s2 == 1 && Shoot_State == FINISH && dart_compete_cnt % 2 == 0)
		{
			cnt_1 ++;
			
			if(cnt_1 % 2 == 1) // 奇数次，进入检测范围
				Gate_State = OPENED;
			
			else		  // 偶数次，离开检测范围
				Gate_State = CLOSED;		
		}

	}
}

/* DMA回调函数 */
void HAL_UART_IdleCpltCallback(UART_HandleTypeDef *huart)
{
	/* 串口1：遥控器 */
	if(huart==(&huart1))
	{
		__HAL_DMA_DISABLE(&hdma_usart1_rx);
		HAL_UART_Receive_DMA(&huart1,(uint8_t*)RC.rt_data,18);
	}
}

/* CAN1回调函数 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	if(hcan->Instance==CAN1)
	{
		uint16_t ID = CAN_Receive_DataFrame(&hcan1,can1_receive_data);     
		switch(ID){
			case 0x201: // Yaw轴, 2006
				M2006_Receive(&yaw_data,can1_receive_data);
			  break;
			case 0x202: // Pitch轴左, 2006
				M2006_Receive(&pitch_l_data,can1_receive_data);
			  break;
			case 0x203: // Pitch轴右, 2006
				M2006_Receive(&pitch_r_data,can1_receive_data);
			  break;
			case 0x204: // 砍刀, 2006
				M2006_Receive(&machete_data,can1_receive_data);		
			  break;			
			default: break;		
		}
	}
}

/* CAN2回调函数 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN2)
    {
		uint16_t ID = CAN_Receive_DataFrame(&hcan2,can2_receive_data);     
        switch(ID){
			case 0x206: // 滑台, 3508
				RM3508_Receive(&slide_table_data, can2_receive_data);
			     break;
			case 0x205: // 皮筋变力, 2006
				M2006_Receive(&rubber_elasticity_data, can2_receive_data);
				 break;
			case 0x208: // 大风车, 6020
				GM6020_Receive(&windmill_data, can2_receive_data);
				break;
			case 0x207: // 下压装置，2006
				M2006_Receive(&pressing_data, can2_receive_data);
				break;	
			
			default: 
				break;
        }
    }
}
