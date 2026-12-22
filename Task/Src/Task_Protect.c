/*!
 * @file    Task_Init.h
 * @author  杨文岐 
 * @date    2024.9.16
 * @brief   断控保护任务
 */

#include "Task_Protect.h"

static uint8_t windmill_flag = 0;
int8_t compete_progress = 0;


void Task_Protect(void *pvParameters)
{	
	static portTickType currentTime;
	for(;;)
	{
		currentTime = xTaskGetTickCount();
		
		/* 看门狗轮询 */
		WatchDog_Polling();
		
		/* 断控保护 */
		if(Remote_State == OFFLINE )		
		{
			/* 调试模式，手动 */
			if(RC_CtrlData.rc.s2 == 3)
			{
				magloader_init_flag = 0;
				Move_Stop();
			}
		}
		else
		{
			/* 调试模式，手动 */
//			if(RC_CtrlData.rc.s2 == 3)
//			{	
				if(windmill_flag == 0)
				{
					yaw_angle_target = yaw_data.Angle; // yaw轴
//					machete_init = machete_data.Angle;
//					machete_target = machete_data.Angle; // 砍刀
					windmill_flag += 1;
				}
//			}
		}

		if(RC_CtrlData.rc.s2 == 1)
		{
			if(yaw_init_state == 3) // 视觉未识别到绿灯
			{
				/* 比赛进程 */
				switch (compete_progress)
				{
					case 0: // 裁判系统自检，打开舱门，1
						compete_progress = 1;
						break;
						
					case 1: // 裁判系统自检结束，关闭舱门，2
//						if(Match_status.game_progress == 2) // 裁判系统自检阶段
//						{
							if(Darts_client.dart_launch_opening_status == 1) // 完全关闭舱门
								compete_progress = 2;						
					//	}
						break;	

					case 2: // 比赛开始，第一次开启飞镖闸门，发射两发，3
						if(Match_status.game_progress == 4) // 比赛中
						{
							if(Darts_client.dart_launch_opening_status == 0) // 完全开启舱门
							{
								compete_progress = 3;
								Shoot_State = RUNNING;
							}						
						}			
						break;				

					case 3: // 第一次关闭飞镖闸门，4
						if(Darts_client.dart_launch_opening_status == 1) // 完全关闭舱门
								compete_progress = 4;	
						break;	

					case 4: // 第二次开启飞镖闸门，发射两发，5
						if(Darts_client.dart_launch_opening_status == 0) // 完全开启舱门
						{		
							compete_progress = 5;
							Shoot_State = RUNNING;
						}
						break;

					case 5: // 第二次关闭飞镖闸门，飞镖结束，6
						if(Darts_client.dart_launch_opening_status == 1) // 完全关闭舱门
								compete_progress = 6;
						break;					

					default:
						break;
				}					
			}
			
			if(yaw_init_state == 0 || yaw_init_state == 1 || yaw_init_state == 2) // 视觉识别到绿灯
			{
				/* 比赛进程 */
				switch (compete_progress)
				{
					case 0: // 裁判系统自检，第一次打开舱门且识别成功，1
						if(Aim_State == ONLINE)
							compete_progress = 1;
						break;
						
					case 1: // 裁判系统自检结束，关闭舱门，2
						if(Aim_State == OFFLINE)
							compete_progress = 2;
						break;	

					case 2: // 比赛开始，第一次开启飞镖闸门，发射两发，3
						if(Aim_State == ONLINE )
						{
							compete_progress = 3;
							Shoot_State = RUNNING;
						}		
						break;	 			

					case 3: // 第一次关闭飞镖闸门，4
						if(Aim_State == OFFLINE && Shoot_State == FINISH && dart_compete_cnt == 2 )
							compete_progress = 4;
						break;	

					case 4: // 第二次开启飞镖闸门，发射两发，5
						if(Aim_State == ONLINE)
						{
							compete_progress = 5;
							Shoot_State = RUNNING;
						}
						break;

					case 5: // 第二次关闭飞镖闸门，飞镖结束，6
						if(Aim_State == OFFLINE)
							compete_progress = 6;
						break;					

					default:
						break;
				}			
			}
			
			
				
		}
		
		
	    vTaskDelayUntil(&currentTime, 1);
	}
}

/* 喂狗回调函数 */
void FeedDog_CallBack(WatchDogp handle)
{
	if(IS_Dog(handle, remote_dog))
		Remote_State = ONLINE;
	if(IS_Dog(handle, aim_dog))
		Aim_State = ONLINE;		
}

/* 看门狗回调函数 */
void WatchDog_CallBack(WatchDogp handle)
{
	if(IS_Dog(handle, remote_dog))
	{
		Remote_State = OFFLINE;
		windmill_flag = 0;
	}
	if(IS_Dog(handle, aim_dog))
		Aim_State = OFFLINE;			
}

