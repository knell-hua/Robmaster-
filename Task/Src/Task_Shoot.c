#include "Task_Shoot.h"

int stop_time = 0, windmill_time = 0, dart_cnt = 0, dart_compete_cnt = 0, arr = 500, shoot_count = 0, cnt_3 = 0, flag_3 = 0;
static uint8_t stuck_flag = 0, machete_flag = 0, windmill_flag = 0, 
	           windmill_init_flag = 0;
uint8_t magloader_init_flag = 0;

void Task_Shoot(void *pvParameters)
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
		if(RC_CtrlData.rc.s2 == 2)  Shoot_Stop();

		/* 发送数据 */
		MotorSend(&hcan2, 0x1FF, can2_send_data);

		vTaskDelayUntil(&currentTime, 1);
	}
}



/* 调试模式 */
static void Debug_Model(void)
{
	switch (Shoot_State)
	{
		case RUNNING:
			Slide_Table_Control(); // 滑台
			Magloader_Control();   // 拨弹
			Windmill_Control();    // 风车
			if(stuck_flag == 3 && machete_flag ==  4 && windmill_flag == 2) // 都已复位
			//if(stuck_flag == 3) // 滑台复位
			{
				Shoot_State = FINISH;
			}
			
			PID_Control(rubber_elasticity_data.Speed, 0, &Rubber_Elasticity_PID);
			limit(Rubber_Elasticity_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
			can2_send_data[0] = (int16_t)Rubber_Elasticity_PID.pid_out;			
			break;

		case FINISH: // 
			
			/* 滑台 */
			can2_send_data[1] = 0;
		
			machete_flag = 0;
			stuck_flag = 0;
			windmill_flag = 0;
			__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 800); // 打开撒放器
		
			Variable_Force_Control(); // 变力	
			break;

		default:
			break;
	}

	/* 风车复位 */
	switch (windmill_init_flag)
	{
		case 0:
			windmill_target = 2719.7; // 固定的初始位置
			Windmill_Init_Pid();
			windmill_time ++;
			if(windmill_time == 1500)
			{
				windmill_target = windmill_data.Angle;
				windmill_init_flag = 1;
			}
			break;

		case 1:
			Windmill_Control_Pid();
			break;

		default:
			break;
	}
	
	/* 拨弹机构复位 */
	switch (magloader_init_flag)
	{
		case 0: // 下压装置反转复位
			pressing_target = -3500;
			Pressing_Device_Pid();
			if(Motor_DetectStuck2(&pressing_data)) // 堵转
				magloader_init_flag = 1;
			break;

		case 1: // 砍刀反转复位
			pressing_target = 0;
			Pressing_Device_Pid();
			machete_target = 2200;
			Machete_Pid();
			if(Motor_DetectStuck2(&machete_data))	
			{
				magloader_init_flag = 2;
				machete_target = 0;
			}	
			break;

		case 2: // 
			Machete_Pid();
			break;
			
		default:
			break;
	}

	HAL_NVIC_DisableIRQ(EXTI4_IRQn); // 禁用中断	
	cnt_1 = -1;
	compete_progress = 0;
}

/* 比赛模式 */
static void Compete_Model(void)
{
	switch (Shoot_State)
	{
		case RUNNING:
			Slide_Table_Control(); // 滑台
			Magloader_Control();   // 拨弹
			Windmill_Control();    // 风车
			if(stuck_flag == 3 && machete_flag ==  4 && windmill_flag == 2) // 都已复位
			//if(stuck_flag == 3) // 滑台复位
			{
				Shoot_State = FINISH;
			}
			
			PID_Control(rubber_elasticity_data.Speed, 0, &Rubber_Elasticity_PID);
			limit(Rubber_Elasticity_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
			can2_send_data[0] = (int16_t)Rubber_Elasticity_PID.pid_out;			
			break;

		case FINISH: // 
			/* 滑台 */
			can2_send_data[1] = 0;
		
			machete_flag = 0;
			stuck_flag = 0;
			windmill_flag = 0;
			__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 800); // 打开撒放器
		
			Variable_Force_Control(); // 变力	

			if(RC_CtrlData.rc.s2 == 1)
			{
				if(dart_compete_cnt % 2 != 0) // 第奇数发镖
				{
					if(shoot_count < 1000)
						shoot_count ++;
					else
					{
						Shoot_State = RUNNING;
						shoot_count = 0;
					}			
				}
			}
			break;

		default:
			break;
	}

	/* 风车复位 */
	switch (windmill_init_flag)
	{
		case 0:
			windmill_target = 2719.7; // 固定的初始位置
			Windmill_Init_Pid();
			windmill_time ++;
			if(windmill_time == 1500)
			{
				windmill_target = windmill_data.Angle;
				windmill_init_flag = 1;
			}
			break;

		case 1:
			Windmill_Control_Pid();
			break;

		default:
			break;
	}
	
	/* 拨弹机构复位 */
	switch (magloader_init_flag)
	{
		case 0: // 下压装置反转复位
			pressing_target = -3500;
			Pressing_Device_Pid();
			if(Motor_DetectStuck2(&pressing_data)) // 堵转
				magloader_init_flag = 1;
			break;

		case 1: // 砍刀反转复位
			pressing_target = 0;
			Pressing_Device_Pid();
			machete_target = 2200;
			Machete_Pid();
			if(Motor_DetectStuck2(&machete_data))	
			{
				magloader_init_flag = 2;
				machete_target = 0;
			}		
			break;

		case 2: // 
			Machete_Pid();
			break;
			
		default:
			break;
	}	
}

/* 急停模式 */
static void Shoot_Stop()
{
	/* 滑台 */
	can2_send_data[1] = 0;
	
	/* 下压装置 */	
	can2_send_data[2] = 0;
	
	/* 砍刀 */
	can1_send_data[3] = 0;
	MotorSend(&hcan1, 0x200, can1_send_data);

	/* 风车 */
	can2_send_data[windmill] = 0;
	
	can2_send_data[0] = 0;
	
	/* 撒放器 */
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 430); 
	
	HAL_NVIC_DisableIRQ(EXTI4_IRQn); // 禁用中断	
	cnt_1 = -1;
	compete_progress = 0;
}


/* 滑台控制 */
static void Slide_Table_Control(void)
{
	switch (stuck_flag)
	{
		case 0: // 初始下拉
			slide_table_target = -3700;
			__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 800); // 打开撒放器
			if(Motor_DetectStuck(&slide_table_data) == 1) // 堵转
				stuck_flag = 1;
			break;
			
		case 1: // 堵转停顿1s
			__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 350); // 关闭撒放器
			slide_table_target = 0;
			stop_time ++;
			if(stop_time > 600)
			{
				stuck_flag = 2;
				stop_time = 0;
				dart_cnt ++; // 第N发镖
				
				if(RC_CtrlData.rc.s2 == 1) // 比赛模式
					dart_compete_cnt ++;
			}
			break;
			
		case 2: // 反转复位到顶点
			slide_table_target = 3700;
			if(Motor_DetectStuck(&slide_table_data) == 1) // 堵转
				stuck_flag = 3;
			break;
			
		case 3:
			can2_send_data[1] = 0;
			break;
		
		default:
			break;
	}
	
	Slide_Table_Pid();
}

/* 拨弹控制 */
static void Magloader_Control()
{
	if(stuck_flag == 2 || stuck_flag == 3)
	{
		switch (machete_flag)
		{
			case 0: // 砍刀下砍
				machete_target = -3200;
				if(Motor_DetectStuck3(&machete_data, machete_target))
					machete_flag = 1;
				break;
				
			case 1: // 下压
				machete_target = 0;
				pressing_target = 4600;
				Pressing_Device_Pid();
				if(Motor_DetectStuck2(&pressing_data)) // 堵转
					machete_flag = 2;
				break;
				
			case 2: // 反转
				pressing_target = -4600;
				Pressing_Device_Pid();
				if(Motor_DetectStuck2(&pressing_data)) // 堵转
					machete_flag = 3;
				break;
				
			case 3: // 砍刀收回
				pressing_target = 0;
				Pressing_Device_Pid();
				machete_target = 3200;
				if(Motor_DetectStuck2(&machete_data))
				{
					machete_flag = 4;
					machete_target = 0;
				}
				break;			
						
			default:
				break;
		}
		Machete_Pid();
	}
}

/* 风车控制 */
static void Windmill_Control()
{
	if((stuck_flag == 2 || stuck_flag == 3) && dart_cnt % 4 != 1) // 每四发中的第一发不进行转动
	{
		switch (windmill_flag)
		{
			case 0:
				if(machete_flag == 0) // 砍刀下砍
				{
					windmill_target += 1365.33f;
					windmill_flag = 1;
				}
				break;

			case 1:
				if(machete_flag == 3) // 砍刀收回
				{
					windmill_target += 1365.33f;
					windmill_flag = 2;
				}
				break;	

			default:
				break;									
		}
	}
	
	if((stuck_flag == 2 || stuck_flag == 3) && dart_cnt % 4 == 1)
	{
		windmill_flag = 2;
	}

	Windmill_Control_Pid();
}

/* 变力控制 */
static void Variable_Force_Control()
{
	rubber_target = (RC_CtrlData.rc.ch3 - 1024) * 10;
	Rubber_Elasticity_Pid();	
}



/* 大砍刀PID */
static void Machete_Pid()
{
	PID_Control(machete_data.Speed, machete_target, &Machete_Speed_PID);		
	limit(Machete_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
	can1_send_data[3] = (int16_t)Machete_Speed_PID.pid_out;	
	MotorSend(&hcan1, 0x200, can1_send_data);
}

/* 下压装置PID */
static void Pressing_Device_Pid()
{
	PID_Control(pressing_data.Speed, pressing_target, &Pressing_Speed_PID);
	limit(Pressing_Speed_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
	can2_send_data[2] = (int16_t)Pressing_Speed_PID.pid_out;	
}

/* 滑台PID */
static void Slide_Table_Pid()
{
	PID_Control(slide_table_data.Speed, slide_table_target, &Slide_Table_Speed_PID);
	limit(Slide_Table_Speed_PID.pid_out, RM3508_LIMIT, -RM3508_LIMIT);
	can2_send_data[1] = (int16_t)Slide_Table_Speed_PID.pid_out;
}

/* 皮筋松紧PID */
static void Rubber_Elasticity_Pid()
{
	limit(rubber_target, 5000, -5000);
	PID_Control(rubber_elasticity_data.Speed, rubber_target, &Rubber_Elasticity_PID);
	limit(Rubber_Elasticity_PID.pid_out, M2006_LIMIT, -M2006_LIMIT);
	can2_send_data[0] = (int16_t)Rubber_Elasticity_PID.pid_out;
}

/* 风车控制PID */ 
static void Windmill_Control_Pid()
{
	PID_Control_Smis(windmill_data.Angle, windmill_target, &Windmill_Place_PID, windmill_data.Speed);
	PID_Control     (windmill_data.Speed, Windmill_Place_PID.pid_out, &Windmill_Speed_PID);		
	limit(Windmill_Speed_PID.pid_out, GM6020_LIMIT, -GM6020_LIMIT);
	can2_send_data[windmill] = (int16_t)Windmill_Speed_PID.pid_out;	
}

/* 风车初始PID */
static void Windmill_Init_Pid()
{
	PID_Control_Smis(windmill_data.MchanicalAngle, windmill_target, &Windmill_Place_PID, windmill_data.Speed);
	PID_Control     (windmill_data.Speed, Windmill_Place_PID.pid_out, &Windmill_Speed_PID);		
	limit(Windmill_Speed_PID.pid_out, GM6020_LIMIT, -GM6020_LIMIT);
	can2_send_data[windmill] = (int16_t)Windmill_Speed_PID.pid_out;	
}
