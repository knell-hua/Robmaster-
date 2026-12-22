
#ifndef __TASK_SHOOT_H__
#define __TASK_SHOOT_H__

#include "Define.h"

extern int8_t compete_progress;

static void Shoot_Stop(void);

/**@brief 调试模式 */
static void Debug_Model(void);

/**@brief 比赛模式 */
static void Compete_Model(void);

/* 风车控制 */
static void Windmill_Control(void);

/* 变力控制 */
static void Variable_Force_Control(void);

/* 滑台控制 */
static void Slide_Table_Control(void);

/* 撒放器控制 */
static void Dispenser_Control(void);

/* 拨弹控制 */
static void Magloader_Control(void);

/* 变力控制 */
static void Variable_Force_Control(void);

/* 大砍刀PID */
static void Machete_Pid(void);

/* 下压装置PID */
static void Pressing_Device_Pid(void);

/* 滑台PID */
static void Slide_Table_Pid(void);

/* 控制皮筋松紧PID */
static void Rubber_Elasticity_Pid(void);

/* 风车控制PID */ 
static void Windmill_Control_Pid(void);

/* 风车初始PID */
static void Windmill_Init_Pid(void);

#endif
