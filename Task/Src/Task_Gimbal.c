#include "Task_Gimbal.h"

/*云台任务*/
void Gimbal_Control(void *pvParameters)
{	
	static portTickType currentTime;
	for(;;)
	{       
		currentTime = xTaskGetTickCount();

		/*断控保护*/
		if(WatchDog_Flag==1)
		{
			Can1_Send_Data[yaw]=0;
			Can1_Send_Data[pitch]=0;				
//			MotorSend(&hcan1, 0x1FF, Can1_Send_Data);
		}	
		
		/*云台归中*/
		if(Init_Flag==0)
			Gimbal_Init();
		
		/*控制云台*/
		if(RxFlag==1&&Init_Flag==1&&WatchDog_Flag==0)
		{
//			joystick_position1=RC_CtrlData.rc.ch0-1024+Yaw_Init;//通道0，Yaw轴
//			joystick_position2=RC_CtrlData.rc.ch1-1024+Pitch_Init;//通道1，Pitch轴	
//			Remote_Yaw_Target = get_output(joystick_position1, Remote_Yaw_Target);
//			Remote_Pitch_Target = get_output2(joystick_position2, Remote_Pitch_Target);	

			Remote_Yaw_Target+=(RC_CtrlData.rc.ch0-1024)*0.1;
			Remote_Pitch_Target+=(RC_CtrlData.rc.ch1-1024)*0.1;
			limit(Remote_Yaw_Target,yaw_anglemax,yaw_anglemin);
			limit(Remote_Pitch_Target,pitch_anglemax,pitch_anglemin);
			
			/*yaw轴*/
			PID_Control_Smis(Yaw_Data.MchanicalAngle, Remote_Yaw_Target, &Gimbal_Place_PID_Yaw, Yaw_Data.Speed);//实际值，期望值，PID参数，实际速度
			PID_Control(Yaw_Data.Speed, Gimbal_Place_PID_Yaw.pid_out, &Gimbal_Speed_PID_Yaw);//实际值，期望值，PID参数
			limit(Gimbal_Speed_PID_Yaw.pid_out,GM6020_LIMIT,-GM6020_LIMIT);//输出限幅		

			
			/*pitch轴*/
			PID_Control_Smis(Pitch_Data.MchanicalAngle, Remote_Pitch_Target, &Gimbal_Place_PID_Pitch, Pitch_Data.Speed);//实际值，期望值，PID参数，实际速度
			PID_Control(Pitch_Data.Speed, Gimbal_Place_PID_Pitch.pid_out, &Gimbal_Speed_PID_Pitch);//实际值，期望值，PID参数			
			limit(Gimbal_Speed_PID_Pitch.pid_out,GM6020_LIMIT,-GM6020_LIMIT);//输出限幅			
			
			
			/*发送数据*/
			Can1_Send_Data[yaw]=(int16_t)Gimbal_Speed_PID_Yaw.pid_out;
			Can1_Send_Data[pitch]=(int16_t)Gimbal_Speed_PID_Pitch.pid_out;				
			MotorSend(&hcan1, 0x1FF, Can1_Send_Data);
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
	Expect_YawInit=QuickCentering(Yaw_Data.MchanicalAngle,4000);
	PID_Control_Smis(Yaw_Data.MchanicalAngle, Expect_YawInit, &Gimbal_Place_PID_Yaw, Yaw_Data.Speed);
	PID_Control(Yaw_Data.Speed, Gimbal_Place_PID_Yaw.pid_out, &Gimbal_Speed_PID_Yaw);	
	limit(Gimbal_Speed_PID_Yaw.pid_out,GM6020_LIMIT,-GM6020_LIMIT);//输出限幅
		
		
	/*pitch轴*/	
	Expect_PitchInit=QuickCentering(Pitch_Data.MchanicalAngle,7000);
	PID_Control_Smis(Pitch_Data.MchanicalAngle, Expect_PitchInit, &Gimbal_Place_PID_Pitch, Pitch_Data.Speed);
	PID_Control(Pitch_Data.Speed, Gimbal_Place_PID_Pitch.pid_out, &Gimbal_Speed_PID_Pitch);					
	limit(Gimbal_Speed_PID_Pitch.pid_out,GM6020_LIMIT,-GM6020_LIMIT);//输出限幅

		
	/*发送数据*/
	Can1_Send_Data[yaw]=(int16_t)Gimbal_Speed_PID_Yaw.pid_out;
	Can1_Send_Data[pitch]=(int16_t)Gimbal_Speed_PID_Pitch.pid_out;
	MotorSend(&hcan1, 0x1FF, Can1_Send_Data);

	if(cnt>800)
	{
		/*记录数据*/
		Yaw_Init=4000;
		Pitch_Init=7000;
		Init_Flag=1; 
		cnt=0;                                                                                                                       				
	}
}

