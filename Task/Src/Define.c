#include "Define.h"

int cnt=0;
uint8_t Remote_Receive_Data[18]={0};
uint8_t RxFlag=0,Init_Flag=0;
float Remote_Yaw_Target,Remote_Pitch_Target;
float Expect_PitchInit=0,Expect_YawInit=0;
float Yaw_Init=0,Pitch_Init=0;
int16_t Can1_Send_Data[4]={0};
uint8_t Can1_Receive_DATA[8]={0};
uint8_t WatchDog_Flag=0;

PID Gimbal_Speed_PID_Pitch = { .Kp=0, .Ki=0, .Kd=0, .limit=200 };
PID_Smis Gimbal_Place_PID_Pitch = { .Kp=0, .Ki=0, .Kd=0, .limit=100 };

PID Gimbal_Speed_PID_Yaw = { .Kp=0, .Ki=0, .Kd=0, .limit=200 };
PID_Smis Gimbal_Place_PID_Yaw = { .Kp=0, .Ki=0, .Kd=0, .limit=100 };

GM6020_TypeDef Yaw_Data,Pitch_Data;
CAN_RxHeaderTypeDef header;
WatchDog_TypeDef Gimbal_Dog;



/*DMA回调函数*/
void HAL_UART_IdleCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart==(&huart1))
	{
		__HAL_DMA_DISABLE(&hdma_usart1_rx);
		HAL_UART_Receive_DMA(&huart1,(uint8_t*)Remote_Receive_Data,18);
		RxFlag=1;
	}
}

/*CAN回调函数*/
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	if(hcan->Instance==CAN1)
	{
		uint16_t ID = CAN_Receive_DataFrame(&hcan1,Can1_Receive_DATA);     
		switch(ID){             
			case 0x205://yaw轴
				GM6020_Receive(&Yaw_Data,Can1_Receive_DATA);
			  break;
			case 0x206://pitch轴
				GM6020_Receive(&Pitch_Data,Can1_Receive_DATA);
				break;			
			default: break;		
		}		
	}
}

/*喂狗回调函数*/
void FeedDog_CallBack(WatchDogp handle)
{
	WatchDog_Flag=0;
}

/*看门狗回调函数*/
void WatchDog_CallBack(WatchDogp handle)
{
	WatchDog_Flag=1;
}

