#ifndef __TASK_CHECK__H__
#define __TASK_CHECK__H__

#define TRIG_H  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_7,GPIO_PIN_SET)
#define TRIG_L  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_7,GPIO_PIN_RESET)

#include "Define.h"

extern void delay_us(uint8_t value);//延时函数

void Distance_1_Check(void);
unsigned long HX711_Read_L(void);	//增益128,读取HX711转换值
void Get_Weight(void);//得到压力传感器数值

#endif
