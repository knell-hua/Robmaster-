/*!
 * @file    Task_Init.h
 * @author  杨文岐 
 * @date    2024.9.28
 * @brief   镖架任务
 */
 
#include "Task_Move.h"

#define ERROR 646
#define LEFT_TARGET  100000 // 丝杆转1圈
#define RIGHT_TARGET 100000 // 丝杆转1圈

uint16_t cnt1 = 0, cnt2 = 0;
int8_t yaw_init_state = 0;

void Task_Move(void *pvParameters)
{	
	static portTickType currentTime;
	for(;;)
	{
		currentTime = xTaskGetTickCount();		
		
		/* 比赛模式，自动 */
		if(RC_CtrlData.rc.s2 == 1)  Compete_Model();
		
		/* 调试模式，手动 */
		if(RC_CtrlData.rc.s2 == 3)  Debug_Model();
		
		/* 急停模式 */
		if(RC_CtrlData.rc.s2 == 2)  Move_Stop();
		
		/* 发送数据 */
		MotorSend(&hcan1, 0x200, can1_send_data);
		
		vTaskDelayUntil(&currentTime, 1);
	}
}


/* 调试模式 */
static void Debug_Model(void)
{	
	if(Aim_State == ONLINE) // 视觉在线
		Aim_Yaw_Place_PID.error_now = abs(aim_rx_infostart.error - ERROR) * (aim_rx_infostart.error - ERROR);		
	else
		yaw_target = (RC_CtrlData.rc.ch0 - 1024) * 7;
	
	Move_Start();
}

/* 比赛模式 */
static void Compete_Model(void)
{
	if(Aim_State == ONLINE) // 视觉在线
		Aim_Yaw_Place_PID.error_now = abs(aim_rx_infostart.error - ERROR) * (aim_rx_infostart.error - ERROR);		
	else
		yaw_target = (RC_CtrlData.rc.ch0 - 1024) * 7;
	
	Move_Start();
}

/* 镖架运动函数 */
static void Move_Start(void)
{
	/* 调试模式，手动 */
	if(RC_CtrlData.rc.s2 == 3)
	{
		/* 可进行视觉调节 */
		if(Shoot_State == FINISH && dart_cnt == 0) // 未蓄力且仅第一次蓄力前进行一次校准
		{
			/* yaw轴 */
			if(Aim_State == ONLINE) // 视觉在线
			{
				if(abs(aim_rx_infostart.error - ERROR) < 20)
					cnt1 ++;
				if(abs(aim_rx_infostart.error - ERROR) > 20)
					cnt2 ++;
				
				if(cnt2 > 50) //使用视觉
				{
					Yaw_Control_State = AIM_CONTROL;
					cnt1 = 0;
					PID_Control_Yaw(&Aim_Yaw_Place_PID);
					PID_Control(yaw_data.Speed, Aim_Yaw_Place_PID.pid_out, &Aim_Yaw_Speed_PID);		
					limit(Aim_Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
					can1_send_data[0] = (int16_t)Aim_Yaw_Speed_PID.pid_out;
					
					if(abs(aim_rx_infostart.error - ERROR) < 20)
					{
						cnt2 = 0;
						cnt1 ++;	
					}	
				}
				
				if(cnt1 > 50) // 不使用视觉
				{
					Yaw_Control_State = NO_AIM_CONTROL;
					cnt2 = 0;
					PID_Control(yaw_data.Speed, 0, &Yaw_Speed_PID);		
					limit(Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
					can1_send_data[0] = (int16_t)Yaw_Speed_PID.pid_out;

					if(abs(aim_rx_infostart.error - ERROR) > 20)
					{
						cnt1 = 0;
						cnt2 ++;
					}					
				}
			}
			else // 视觉不在线，调试
			{
				Yaw_Control_State = NO_AIM_CONTROL;
				limit(yaw_target, 5000, -5000);
				PID_Control(yaw_data.Speed, yaw_target, &Yaw_Speed_PID);		
				limit(Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
				can1_send_data[0] = (int16_t)Yaw_Speed_PID.pid_out;
			}		
		}
		/* 不可进行视觉调节 */
		else
		{
			limit(yaw_target, 5000, -5000);
			PID_Control(yaw_data.Speed, yaw_target, &Yaw_Speed_PID);		
			limit(Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
			can1_send_data[0] = (int16_t)Yaw_Speed_PID.pid_out;
		}
	}
	
	/* 比赛模式，自动 */
	if(RC_CtrlData.rc.s2 == 1)
	{
		if(Match_status.game_progress == 2) // 裁判系统自检阶段
		{
			if(Darts_client.dart_launch_opening_status == 0) // 完全开启
			{
				if(Aim_State == OFFLINE) // 未识别到绿灯
				{
					switch (yaw_init_state)
					{
						case -1:
							yaw_init_state = 0;
						break;
						
						case 0: // 右转，1
							yaw_angle_target += RIGHT_TARGET;
							yaw_init_state = 1;
							break;
							
						case 1: // 转到位并左转, 2
							if(abs(yaw_data.Angle - yaw_angle_target) <= 10000)
							{
								yaw_angle_target = yaw_angle_init - LEFT_TARGET;
								yaw_init_state = 2;
							}
							break;	

						case 2: // 右转回到初始位置,并禁用视觉，使用裁判系统进行判断，3
							if(abs(yaw_data.Angle - yaw_angle_target) <= 10000)
							{
								yaw_angle_target = yaw_angle_init;
								yaw_init_state = 3;
							}	
							break;	

						default:
							break;
					}
					
					PID_Control_Smis(yaw_data.Angle, yaw_angle_target, &Yaw_Place_PID, yaw_data.Speed);
					PID_Control(yaw_data.Speed, Yaw_Place_PID.pid_out, &Yaw_Speed_PID);		
					limit(Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
					can1_send_data[0] = (int16_t)Yaw_Speed_PID.pid_out;
				}
				else // 识别到绿灯
				{
					if(abs(aim_rx_infostart.error - ERROR) < 20)
						cnt1 ++;
					if(abs(aim_rx_infostart.error - ERROR) > 20)
						cnt2 ++;
					
					if(cnt2 > 50) //使用视觉
					{
						Yaw_Control_State = AIM_CONTROL;
						cnt1 = 0;
						PID_Control_Yaw(&Aim_Yaw_Place_PID);
						PID_Control(yaw_data.Speed, Aim_Yaw_Place_PID.pid_out, &Aim_Yaw_Speed_PID);		
						limit(Aim_Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
						can1_send_data[0] = (int16_t)Aim_Yaw_Speed_PID.pid_out;
						
						if(abs(aim_rx_infostart.error - ERROR) < 20)
						{
							cnt2 = 0;
							cnt1 ++;	
						}	
					}
					
					if(cnt1 > 50) // 不使用视觉
					{
						Yaw_Control_State = NO_AIM_CONTROL;
						cnt2 = 0;
						PID_Control(yaw_data.Speed, 0, &Yaw_Speed_PID);		
						limit(Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
						can1_send_data[0] = (int16_t)Yaw_Speed_PID.pid_out;

						if(abs(aim_rx_infostart.error - ERROR) > 20)
						{
							cnt1 = 0;
							cnt2 ++;
						}
						
						if(compete_progress == 3) // 第一次打开飞镖闸并已经对准
							Shoot_State = RUNNING;
					}
				}	
			}		
		}		
		
		/* 可进行视觉调节 */
		if(Shoot_State == FINISH && compete_progress == 1) // 未蓄力且在自检阶段进行校准
		{
			/* yaw轴 */
			if(Aim_State == ONLINE) // 视觉在线
			{
				if(abs(aim_rx_infostart.error - ERROR) < 20)
					cnt1 ++;
				if(abs(aim_rx_infostart.error - ERROR) > 20)
					cnt2 ++;
				
				if(cnt2 > 50) //使用视觉
				{
					Yaw_Control_State = AIM_CONTROL;
					cnt1 = 0;
					PID_Control_Yaw(&Aim_Yaw_Place_PID);
					PID_Control(yaw_data.Speed, Aim_Yaw_Place_PID.pid_out, &Aim_Yaw_Speed_PID);		
					limit(Aim_Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
					can1_send_data[0] = (int16_t)Aim_Yaw_Speed_PID.pid_out;
					
					if(abs(aim_rx_infostart.error - ERROR) < 20)
					{
						cnt2 = 0;
						cnt1 ++;	
					}	
				}
				
				if(cnt1 > 50) // 不使用视觉
				{
					Yaw_Control_State = NO_AIM_CONTROL;
					cnt2 = 0;
					PID_Control(yaw_data.Speed, 0, &Yaw_Speed_PID);		
					limit(Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
					can1_send_data[0] = (int16_t)Yaw_Speed_PID.pid_out;

					if(abs(aim_rx_infostart.error - ERROR) > 20)
					{
						cnt1 = 0;
						cnt2 ++;
					}
					
					if(compete_progress == 3) // 第一次打开飞镖闸并已经对准
						Shoot_State = RUNNING;
				}
			}
			else // 视觉不在线，调试
			{
				Yaw_Control_State = NO_AIM_CONTROL;
				limit(yaw_target, 5000, -5000);
				PID_Control(yaw_data.Speed, yaw_target, &Yaw_Speed_PID);		
				limit(Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
				can1_send_data[0] = (int16_t)Yaw_Speed_PID.pid_out;
			}		
		}
		/* 不可进行视觉调节 */
		else
		{
			limit(yaw_target, 5000, -5000);
			PID_Control(yaw_data.Speed, yaw_target, &Yaw_Speed_PID);		
			limit(Yaw_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
			can1_send_data[0] = (int16_t)Yaw_Speed_PID.pid_out;	
		}		
	}	
		
	
	/* Pitch轴 */
	pitch_target = -(RC_CtrlData.rc.ch1 - 1024) * 5;
	limit(pitch_target, 5000, -5000);
	
	PID_Control(pitch_l_data.Speed, pitch_target, &Pitch_l_Speed_PID);
	PID_Control(pitch_r_data.Speed, pitch_target, &Pitch_r_Speed_PID);
	
	limit(Pitch_l_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
	limit(Pitch_l_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
	
	can1_send_data[1] = (int16_t)Pitch_l_Speed_PID.pid_out;
	can1_send_data[2] = (int16_t)Pitch_r_Speed_PID.pid_out;
	
	/* 发镖 */
	if(RC_CtrlData.rc.ch2 > 1680)
		Shoot_State = RUNNING;	
}

