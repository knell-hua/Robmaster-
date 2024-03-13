#include "Task_WatchDog.h"


/*¿´ÃÅ¹·ÂÖÑ¯*/
void WatchDog_Task(void *pvParameters)
{
	portTickType xLastWakeTime;
	xLastWakeTime=xTaskGetTickCount();
	for(;;)
	{
		WatchDog_Polling();
		vTaskDelayUntil(&xLastWakeTime,1);
	}
}
