#include "Task_Check.h"

#define GapValue_L 57
#define GapValue_R 60

int upedge = 0;
int downEdge = 0;
float distance = 0;
static uint16_t cnt1 = 0, cnt2 = 0;
uint8_t cnt_ = 0;
uint32_t HX711_Buffer_L, HX711_Buffer_R;
uint32_t Weight_Maopi_L = 8183380, Weight_Maopi_R = 8041844;
signed long Weight_Shiwu_L, Weight_Shiwu_R;
signed long raw_weight_l, raw_weight_r, final_weight;
KalmanFilter kf_l, kf_r;

void Task_Check(void *pvParameters)
{
	static portTickType currentTime;
		
	for(;;)
	{
		currentTime = xTaskGetTickCount();

		Distance_1_Check(); // 超声波检测
		
		
		if(cnt_ < 10)
		{
			cnt_++;
			Get_Weight();
		}
		else
			Get_Weight(); //获取重量		

		vTaskDelayUntil(&currentTime, 1);
	}
}

void delay_us(uint8_t value)
{
	uint8_t i;
	for(i=value;i>0;i--);
}

unsigned long HX711_Read_L(void)	//增益128
{
	unsigned long count; 
	unsigned char i; 
  	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_RESET);//模块没准备好时，单片机在CLK线上输出低电平
  	count = 0;
	int ii = 0;
	while(1)
	{
		if(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_4) == 0)
		{
			delay_us(1);
			if(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_4) == 0)
			{
				break;
			}			
		}
		
		ii ++;
		if(ii >= 1000000)
		{
			break;
		}
	}
	delay_us(1);
  	for(i = 0;i < 24;i ++)
	{ 			
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_SET);
		delay_us(1);
	  	count = count << 1; 	
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_RESET);		
	  	if(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_4) == 1)//读入数据
		{
			count++; 
		}			
	} 
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_SET);
	delay_us(2);
    count = count^0x800000;//第25个脉冲下降沿来时，转换数据
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_RESET);
	return(count);
}

unsigned long HX711_Read_R(void)	//增益128
{
	unsigned long count; 
	unsigned char i; 
  	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);//模块没准备好时，单片机在CLK线上输出低电平
  	count = 0;
	int ii = 0;
	while(1)
	{
		if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == 0)
		{
			delay_us(1);
			if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == 0)
			{
				break;
			}			
		}
		
		ii ++;
		if(ii >= 1000000)
		{
			break;
		}
	}
	delay_us(1);
  	for(i = 0;i < 24;i ++)
	{ 			
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
		delay_us(1);
	  	count = count << 1; 	
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);		
	  	if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == 1)//读入数据
		{
			count++; 
		}			
	} 
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
	delay_us(2);
    count = count ^ 0x800000;//第25个脉冲下降沿来时，转换数据
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
	return(count);
}


void Get_Weight(void)
{
	HX711_Buffer_L = HX711_Read_L();
	if(HX711_Buffer_L > Weight_Maopi_L - 200)			
	{	
		Weight_Shiwu_L = HX711_Buffer_L;
		Weight_Shiwu_L = Weight_Shiwu_L - Weight_Maopi_L;				//去皮
		Weight_Shiwu_L = (signed long)((float)Weight_Shiwu_L / GapValue_L);																
	}
	else
		Weight_Shiwu_L = 0;
	raw_weight_l = Kalman_Update(&kf_l, Weight_Shiwu_L);

	
	HX711_Buffer_R = HX711_Read_R();
	if(HX711_Buffer_R > Weight_Maopi_R - 200)			
	{	
		Weight_Shiwu_R = HX711_Buffer_R;
		Weight_Shiwu_R = Weight_Shiwu_R - Weight_Maopi_R;				//去皮
		Weight_Shiwu_R = (signed long)((float)Weight_Shiwu_R / GapValue_R);
	}	
	else
		Weight_Shiwu_R = 0;	
	raw_weight_r = Kalman_Update(&kf_r, Weight_Shiwu_R);

	/* 最终拉力 */
	final_weight = raw_weight_l + raw_weight_r;
}



/* 输入捕获回调函数 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef*htim)
{
	if(htim == &htim1 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
	{
		upedge = HAL_TIM_ReadCapturedValue(htim,TIM_CHANNEL_1);
		downEdge = HAL_TIM_ReadCapturedValue(htim,TIM_CHANNEL_2);	
	}

}

/* 超声波模块 */
void Distance_1_Check()
{
	TRIG_H;
	delay_us(12);
	TRIG_L;
	__HAL_TIM_SET_COUNTER(&htim1, 0);
	vTaskDelay(10);
	distance = ((downEdge - upedge) * 0.034) / 2;	
}
