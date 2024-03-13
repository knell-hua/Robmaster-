#include "Task_Init.h"

TaskHandle_t Gimbal_Control_Handle;
TaskHandle_t WatchDog_Task_Handle;
	
/*云台控制*/
void Gimbal_Control(void *pvParameters);

/*看门狗轮询*/
void WatchDog_Task(void *pvParameters);


void StartTask()
{ 
	Remote_Yaw_Target=Yaw_Init;
	Remote_Pitch_Target=Pitch_Init;
	
	/*看门狗初始化*/
	WatchDog_Init(&Gimbal_Dog,40);
	
	/*CAN1初始化*/
	HAL_CAN_Start(&hcan1);  
	HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
	CanFilter_Init(&hcan1);								
	
	/*串口1（DMA）初始化*/
	__HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart1,(uint8_t*)Remote_Receive_Data,18);
	
	/*创建任务*/
	xTaskCreate(Gimbal_Control, "Gimbal_Control",128, NULL,6,&Gimbal_Control_Handle);
	xTaskCreate(WatchDog_Task,"WatchDog_Task",128,NULL,osPriorityNormal,&WatchDog_Task_Handle);
}

