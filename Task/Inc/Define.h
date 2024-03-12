#ifndef __DEFINR_H__
#define __DEFINR_H__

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

#define yaw_anglemax 5000
#define yaw_anglemin 3000
#define pitch_anglemax 7500
#define pitch_anglemin 6500

extern uint8_t Remote_Receive_Data[18];
extern uint8_t RxFlag,Init_Flag;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern float Remote_Yaw_Target,Remote_Pitch_Target;
extern float joystick_position1,joystick_position2;
extern float Expect_PitchInit,Expect_YawInit;
extern float Yaw_Init,Pitch_Init;
extern uint8_t Can1_Send_Data[8],Can1_Receive_DATA[8];
extern PID Gimbal_Speed_PID;
extern PID_Smis Gimbal_Place_PID;
extern GM6020_TypeDef Yaw,Pitch;
extern CAN_RxHeaderTypeDef header;
extern int cnt;
//extern WatchDog_TypeDef Gimbal_Dog_Yaw,Gimbal_Dog_Pitch;

int get_output(float joystick_position,float last_output);
int get_output2(float joystick_position2,float last_output2);

#endif

