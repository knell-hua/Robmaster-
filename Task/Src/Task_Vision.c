#include "Task_Vision.h"

void Task_Vision(void *pvParameters)
{	
	static portTickType currentTime;
	for(;;)
	{
		currentTime = xTaskGetTickCount();
		
        //Calibrate(1); // 内八，向视觉请求通信

		if(RC_CtrlData.rc.ch2 < 380) //左摇杆向左打
			VCOMM_Transmit(0, 1, (uint8_t*)(&aim_tx_infostart), sizeof(aim_tx_infostart)); // 发送信号，视觉控制yaw轴
			
		
		vTaskDelayUntil(&currentTime, 1);
	}
}
