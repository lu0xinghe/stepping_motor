#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "Trapezoidal_drive.h"
/**
  * 函    数：按键初始化
  * 参    数：无
  * 返 回 值：无
  */
extern uint16_t CR1，CR2;
  
void Key_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);		//开启GPIOB的时钟
	
	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_5;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);						//将PB1和PB11引脚初始化为上拉输入
}

/**
  * 函    数：按键获取键码
  * 参    数：无
  * 返 回 值：按下按键的键码值，范围：0~2，返回0代表没有按键按下
  * 注意事项：此函数是阻塞式操作，当按键按住不放时，函数会卡住，直到按键松手
  */
uint8_t Key1_Num = 0, Key2_Num = 0;
uint8_t Key_GetNum(void)
{
			//定义变量，默认键码值为0
	
	if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_6) == 0 && CR1==1000)			//读PB1输入寄存器的状态，如果为0，则代表按键1按下
	{
		Key1_Num = 1;												//置键码为1
        CR1=0;
        TIM2->CCR1=0;
        TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Disable);
        TIM_ITConfig(TIM2 , TIM_IT_CC1, DISABLE);
        return Key1_Num;
	}
	
	else if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5) == 0 && CR2==1000)			//读PB11输入寄存器的状态，如果为0，则代表按键2按下
	{
		Key2_Num = 1;												//置键码为2
        CR2=0; 
        TIM2->CCR2=0;
        TIM_CCxCmd(TIM2, TIM_Channel_2, TIM_CCx_Disable);
        TIM_ITConfig(TIM2 , TIM_IT_CC2, DISABLE);
        
        TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Enable);
        TIM_ITConfig(TIM2 , TIM_IT_CC1, ENABLE);
        
        return Key2_Num;
	}
	
	return 0;			//返回键码值，如果没有按键按下，所有if都不成立，则键码为默认值0
}
