#ifndef __TASK_INIT__H__
#define __TASK_INIT__H__

#include "Define.h"

/*云台控制*/
void Gimbal_Control(void *pvParameters);

/*看门狗轮询*/
void WatchDog_Task(void *pvParameters);

/*创建任务*/
void StartTask(void);

#endif
