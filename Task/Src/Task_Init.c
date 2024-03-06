#include "Task_Init.h"

TaskHandle_t Gimbal_Control_Handle;
	
/*云台控制*/
void Gimbal_Control(void *pvParameters);

void StartTask()
{ 
//	/*看门狗初始化*/
//	WatchDog_Init(&Gimbal_Dog_Yaw, 15);
//    WatchDog_Init(&Gimbal_Dog_Pitch, 15);
	
	/*CAN初始化*/
	HAL_CAN_Start(&hcan1);  
	HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
	CanFilter_Init(&hcan1);								
	
	/*串口1（DMA）初始化*/
	__HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart1,(uint8_t*)Remote_Receive_Data,18);
	
	/*创建任务*/
	xTaskCreate(Gimbal_Control, "Gimbal_Control",128, NULL,6,&Gimbal_Control_Handle);
}

