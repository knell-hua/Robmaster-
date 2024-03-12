#include "Task_Gimbal.h"

/*云台任务*/
void Gimbal_Control(void *pvParameters)
{	
	static portTickType currentTime;
	for(;;)
	{       
		currentTime = xTaskGetTickCount();

		if(Init_Flag==0)
		{
			Gimbal_Init();
		}
		
		/*控制云台*/
		if(RxFlag==1&&Init_Flag==1)
		{
			joystick_position1=RC_CtrlData.rc.ch0-1024+Yaw_Init;//通道0，Yaw轴
			joystick_position2=RC_CtrlData.rc.ch1-1024+Pitch_Init;//通道1，Pitch轴	
			Remote_Yaw_Target = get_output(joystick_position1, Remote_Yaw_Target);
			Remote_Pitch_Target = get_output2(joystick_position2, Remote_Pitch_Target);	
			
			/*yaw轴*/
			PID_Control_Smis(Yaw.Angle, Remote_Yaw_Target, &Gimbal_Place_PID, Yaw.Speed);//实际值，期望值，PID参数，实际速度
			PID_Control(Yaw.Speed, Gimbal_Place_PID.pid_out, &Gimbal_Speed_PID);//实际值，期望值，PID参数
			limit(Gimbal_Speed_PID.pid_out,GM6020_LIMIT,-GM6020_LIMIT);//输出限幅
			Can1_Send_Data[0]=((int16_t)Gimbal_Speed_PID.pid_out)/256;
			Can1_Send_Data[1]=((int16_t)Gimbal_Speed_PID.pid_out)%256;			
			
			/*pitch轴*/
			PID_Control_Smis(Pitch.Angle, Remote_Pitch_Target, &Gimbal_Place_PID, Pitch.Speed);//实际值，期望值，PID参数，实际速度
			PID_Control(Pitch.Speed, Gimbal_Place_PID.pid_out, &Gimbal_Speed_PID);//实际值，期望值，PID参数			
			limit(Gimbal_Speed_PID.pid_out,GM6020_LIMIT,-GM6020_LIMIT);//输出限幅
			Can1_Send_Data[2]=((int16_t)Gimbal_Speed_PID.pid_out)/256;
			Can1_Send_Data[3]=((int16_t)Gimbal_Speed_PID.pid_out)%256;			
			
			/*发送数据*/
			CAN_Send_StdDataFrame(&hcan1,0x1FF,Can1_Send_Data);
			HAL_Delay(10);			 
			RxFlag=0;
		}
	    vTaskDelayUntil(&currentTime, 2);
	}
}

/*云台归中函数*/
void Gimbal_Init()
{
	cnt++;
	
	/*yaw轴*/
	Expect_YawInit=QuickCentering(Yaw.MchanicalAngle,4000);
	PID_Control_Smis(Yaw.MchanicalAngle, Expect_YawInit, &Gimbal_Place_PID, Yaw.Speed);
	PID_Control(Yaw.Speed, Gimbal_Place_PID.pid_out, &Gimbal_Speed_PID);	
	limit(Gimbal_Speed_PID.pid_out,GM6020_LIMIT,-GM6020_LIMIT);//输出限幅
	Can1_Send_Data[0]=((int16_t)Gimbal_Speed_PID.pid_out)/256;
	Can1_Send_Data[1]=((int16_t)Gimbal_Speed_PID.pid_out)%256;			
			
	/*pitch轴*/	
	Expect_PitchInit=QuickCentering(Pitch.MchanicalAngle,7000);
	PID_Control_Smis(Pitch.MchanicalAngle, Expect_PitchInit, &Gimbal_Place_PID, Pitch.Speed);
	PID_Control(Pitch.Speed, Gimbal_Place_PID.pid_out, &Gimbal_Speed_PID);					
	limit(Gimbal_Speed_PID.pid_out,GM6020_LIMIT,-GM6020_LIMIT);//输出限幅
	Can1_Send_Data[2]=((int16_t)Gimbal_Speed_PID.pid_out)/256;
	Can1_Send_Data[3]=((int16_t)Gimbal_Speed_PID.pid_out)%256;
			
	/*发送数据*/
	CAN_Send_StdDataFrame(&hcan1,0x1FF,Can1_Send_Data);
	HAL_Delay(10);			 


	if(cnt>800)
	{
		/*记录数据*/
		Yaw_Init=Yaw.MchanicalAngle;
		Pitch_Init=Pitch.MchanicalAngle;
		Init_Flag=1; 
		cnt=0;				
	}
}
