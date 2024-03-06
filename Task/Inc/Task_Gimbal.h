#ifndef __TASK_GIMBAL_H__
#define __TASK_GIMBAL_H__

#include "Define.h"

/*控制云台*/
void Gimbal_Control(void *pvParameters);

/*云台归中*/
void Gimbal_Init(void);

#endif
