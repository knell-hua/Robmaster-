/*!
 * @file    Task_Init.h
 * @author  杨文岐 
 * @date    2024.9.16
 * @brief   初始化任务
 */

#include "Task_Init.h"

TaskHandle_t Task_Referee_Handle;
TaskHandle_t Task_Move_Handle;
TaskHandle_t Task_Protect_Handle;
TaskHandle_t Task_Shoot_Handle;
TaskHandle_t Task_Vision_Handle;
TaskHandle_t Task_Check_Handle;

/* 初始化任务 */
void StartTask()
{	
	RMQueueInit(&referee_queue, REFEREE_BUFFER_LEN, RM_QUEUE_LEN);
	
	/* 看门狗初始化 */
	WatchDog_Init(&remote_dog, 40);
	WatchDog_Init(&referee_dog, 40);
	WatchDog_Init(&aim_dog, 2000);	
	
	/* 输入捕获初始化 */
	HAL_TIM_Base_Start(&htim1);
	HAL_TIM_IC_Start(&htim1,TIM_CHANNEL_1);
	HAL_TIM_IC_Start_IT(&htim1,TIM_CHANNEL_2);	
		
	/* PWM初始化 */
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);   

	/*q:过程噪声（越小越信任预测，根据实际调整），r:测量噪声（越大越信任预测），p:初始估计误差 初始值（假设零点为0）*/
	Kalman_Init(&kf_l, 0.03f, 0.1f, 1.0f, 0.0f);
	Kalman_Init(&kf_r, 0.03f, 0.1f, 1.0f, 0.0f);	
	
	//让交互力传感器工作在正常状态	
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_5,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_RESET);

	/* CAN1初始化 */
	HAL_CAN_Start(&hcan1);  
	HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
	CanFilter_Init(&hcan1);								

	/* CAN2初始化 */
	HAL_CAN_Start(&hcan2);  
	HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO1_MSG_PENDING);
	CanFilter_Init(&hcan2);
	
	/* 串口1（遥控器）初始化 */
	__HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart1,(uint8_t*)RC.rt_data,18);

	/* 串口2 */
//	__HAL_UART_ENABLE_IT(&huart2,UART_IT_IDLE);
	//HAL_UART_Receive_DMA_double(&huart2, Usart2_Referee_buffer[0] ,Usart2_Referee_buffer[1], REFEREE_BUFFER_LEN);
    HAL_UART_Receive_DMA(&huart2, RMQueueGetEndPtr(&referee_queue), 50);

	/* 创建任务 */
	xTaskCreate(Task_Referee,  "Task_Referee", 128, NULL, osPriorityNormal, &Task_Referee_Handle);	
	xTaskCreate(Task_Move,     "Task_Move",    128, NULL, osPriorityNormal, &Task_Move_Handle);
	xTaskCreate(Task_Protect,  "Task_Protect", 128, NULL, osPriorityNormal, &Task_Protect_Handle);					
	xTaskCreate(Task_Shoot,    "Task_Shoot",   128, NULL, osPriorityNormal, &Task_Shoot_Handle);
	xTaskCreate(Task_Vision,   "Task_Vision",  128, NULL, osPriorityNormal, &Task_Vision_Handle);
	xTaskCreate(Task_Check,   "Task_Check",  128, NULL, osPriorityNormal, &Task_Check_Handle);
}

