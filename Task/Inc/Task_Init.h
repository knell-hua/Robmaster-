/*!
 * @file    Task_Init.h
 * @author  杨文岐 
 * @date    2024.3.19
 * @brief   初始化任务头文件
 */

#ifndef __TASK_INIT__H__
#define __TASK_INIT__H__

#include "Define.h"

/**
* @brief 镖架移动任务
*/
void Task_Move(void *pvParameters);

/**
* @brief 发射任务
*/
void Task_Shoot(void *pvParameters);

/**
* @brief 裁判系统解包任务
*/
void Task_Referee(void *pvParameters);

/**
* @brief 保护任务
*/
void Task_Protect(void *pvParameters);

/**
* @brief 视觉通信任务
*/
void Task_Vision(void *pvParameters);

void Task_Check(void *pvParameters);

/**
* @brief 初始化任务
*/
void StartTask(void);

#endif
