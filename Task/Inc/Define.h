/*!
 * @file    Define.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   定义和函数头文件
 */

#ifndef __DEFINE_H__
#define __DEFINE_H__

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "CANDrive.h"
#include "PID.h"
#include "remote.h"
#include <motor.h>
#include "usart.h"
#include <WatchDog.h>
#include "tim.h"
#include "semphr.h"
#include "CRC.h"
#include "Referee_unpack.h"
#include "RMQueue.h"
#include "DMA_double_buffer.h"
#include "kalman.h"
#include "VCOMCOMM.h"
#include "math.h"

#define yaw   		    0		// Yaw轴，2006
#define pitch_l 		1 		// Pitch轴左，2006
#define pitch_r   		2		// Pitch轴左，2006
#define slide_table		1		// 滑台，3508
#define rubber			0		// 皮筋变力，2006
#define windmill		3		// 风车，6020

#define abs(x) 					((x)>0? (x):(-(x)))

/* 接收数据结构体 */
typedef struct
{
    float error;
} Aim_Rx_info;
extern Aim_Rx_info aim_rx_infostart;

/* 发送数据结构体 */
typedef struct
{
    int data;
} Aim_Tx_info;
extern Aim_Tx_info aim_tx_infostart;
extern uint8_t aim_rc_flag;

/* 发射状态 */
typedef enum
{
	RUNNING = 0, // 运行
	FINISH,		 // 结束
}SHOOT_STATE_ENUM;
extern SHOOT_STATE_ENUM Shoot_State;

typedef enum
{
	OPENED = 0, // 开启
	CLOSED,		 // 关闭
}GATE_STATE_ENUM;
extern GATE_STATE_ENUM Gate_State;

/* yaw轴控制状态 */
typedef enum
{
	AIM_CONTROL = 0, // 开启
	NO_AIM_CONTROL,		 // 关闭
}YAW_STATE_ENUM;
extern YAW_STATE_ENUM Yaw_Control_State;

/* 在线状态 */
typedef enum
{
	ONLINE = 0,
	OFFLINE
}LINE_ENUM;
extern LINE_ENUM Aim_State, Remote_State;
extern LINE_ENUM Yaw_State, Pitch_L_State, Pitch_R_State, Machete_State,
		  Slide_Table_State, Rubber_Elasticity_State, Windmill_State, Pressing_State;

/* 遥控器接收 */
typedef struct
{
	uint8_t remote_state;
	uint8_t rt_data[18];
	uint8_t rx_ct_right;
	uint8_t rx_ct_left;	
}Remote_t;
extern Remote_t RC;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart3_rx;

/* CAN */
extern int16_t can1_send_data[4];
extern int16_t can2_send_data[4];
extern uint8_t can1_receive_data[8];
extern CAN_RxHeaderTypeDef header;

/* 看门狗 */
extern WatchDog_TypeDef remote_dog;
extern WatchDog_TypeDef referee_dog;
extern WatchDog_TypeDef aim_dog;
extern DMA_HandleTypeDef hdma_usart2_rx;

/* 拉力传感器 */
extern signed long pull_data;
extern int dart_compete_cnt;
extern int8_t cnt_1;

/* PID */
extern PID 	    Aim_Yaw_Place_PID;
extern PID 	    Aim_Yaw_Speed_PID;

extern PID_Smis 	 Yaw_Place_PID;
extern PID 	 Yaw_Speed_PID; 

extern PID Pitch_l_Speed_PID;
extern PID Pitch_r_Speed_PID;

extern PID Slide_Table_Speed_PID;

extern PID Rubber_Elasticity_PID;

extern PID_Smis Windmill_Place_PID;
extern PID 	    Windmill_Speed_PID;

extern PID 	 	Machete_Speed_PID;

extern PID		Pressing_Speed_PID;

/* 镖架 */
extern float yaw_target, yaw_angle_target, yaw_angle_init, pitch_target, slide_table_target, rubber_target, windmill_target, machete_target, machete_init, pressing_target;

/* 电机数据结构体 */
extern M2006_TypeDef yaw_data, pitch_l_data, pitch_r_data, rubber_elasticity_data, machete_data, pressing_data;;
extern RM3508_TypeDef slide_table_data;
extern GM6020_TypeDef windmill_data;

/* 裁判系统结构体 */
extern RMQueue_Handle referee_queue;

//定义2个串口缓冲区当做DMA双缓冲区
extern uint8_t Usart2_Referee_buffer[2][REFEREE_BUFFER_LEN];

/* 任务句柄 */
extern TaskHandle_t Task_Referee_Handle;
extern TaskHandle_t Task_Move_Handle;
extern TaskHandle_t Task_Shoot_Handle;


/**@brief 云台关闭*/
void Move_Stop(void);

/**@brief 比赛模式 */
void Compete_Model(void);

/**@brief 急停模式*/
void STOPControlProcess(void);

#endif

