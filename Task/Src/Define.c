#include "Define.h"

int cnt=0;
uint8_t Remote_Receive_Data[18]={0};
uint8_t RxFlag=0,Init_Flag=0;
float Remote_Yaw_Target,Remote_Pitch_Target;
float joystick_position1,joystick_position2;
float Expect_PitchInit=0,Expect_YawInit=0;
float Yaw_Init=0,Pitch_Init=0;
uint8_t Can1_Send_Data[8]={0},Can1_Receive_DATA[8]={0};

PID Gimbal_Speed_PID = { .Kp=10, .Ki=2, .Kd=1, .limit=200 };
PID_Smis Gimbal_Place_PID = { .Kp=1, .Ki=1, .Kd=-2, .limit=100 };

GM6020_TypeDef Yaw,Pitch;
CAN_RxHeaderTypeDef header;
//WatchDog_TypeDef Gimbal_Dog_Yaw,Gimbal_Dog_Pitch;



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
				GM6020_Receive(&Yaw,Can1_Receive_DATA);
//	  		Feed_Dog(&Gimbal_Dog_Yaw);
			  break;
			case 0x206://pitch轴
				GM6020_Receive(&Pitch,Can1_Receive_DATA);
//		  	Feed_Dog(&Gimbal_Dog_Pitch);				
				break;			
			default: break;		
		}		
	}
}

///*喂狗回调函数*/
//void FeedDog_CallBack(WatchDogp handle)
//{
//	switch (handle->ID)
//	{
//		case 1:

//	}
//}

//osStatus_t GM6020_Motor_Temp(GM6020_TypeDef *dst)
//{
//	if (dst->temp >80)
//		return osError;
//	else
//		return osOK;
//}

/*遥控器数据处理*/
int get_output(float joystick_position,float last_output) 
{
    static int previous_position = 0;

    if (joystick_position == Yaw_Init) 
	{
        return last_output; // 摇杆在原位时输出保持不变
    } 
	else 
	{
        // 摇杆位置变化量
        int delta = joystick_position - previous_position;

        // 更新输出值
        int new_output = last_output + delta;
        
        // 输出值限制在最大输出值范围内
        if (new_output > yaw_anglemax) {
          new_output = yaw_anglemax;
        } else if (new_output < yaw_anglemin) {
            new_output =yaw_anglemin;
        }

        // 更新上一次摇杆位置
        previous_position = joystick_position;

        return new_output;
    }
}
int get_output2(float joystick_position2,float last_output2) 
{
    static int previous_position2 = 0;

    if (joystick_position2 == Pitch_Init) 
	{
        return last_output2; // 摇杆在原位时输出保持不变
    } 
	else 
	{
        // 摇杆位置变化量
        int delta2 = joystick_position2 - previous_position2;

        // 更新输出值
        int new_output2 = last_output2 + delta2;
        
        // 输出值限制在最大输出值范围内
        if (new_output2 > pitch_anglemax) {
          new_output2 = pitch_anglemax;
        } else if (new_output2 < pitch_anglemin) {
            new_output2 =pitch_anglemin;
        }

        // 更新上一次摇杆位置
        previous_position2 = joystick_position2;

        return new_output2;
    }
}
