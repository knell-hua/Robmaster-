#ifndef __TASK_MOVE_H__
#define __TASK_MOVE_H__

#include "Define.h"

extern int8_t compete_progress;

extern int dart_cnt, dart_compete_cnt;


/**@brief 调试模式 */
static void Debug_Model(void);

/**@brief 比赛模式 */
static void Compete_Model(void);

/* 镖架运动函数 */
static void Move_Start(void);

#endif
