#include "stm32f10x.h" 
#include "Trapezoidal_drive.h"
#include "Coordinate calculation.h"
#include "Timer.h"
#include "PWM.h"
#include "Key.h"

int TIM;			//定义在定时器中断里自增的变量

int pulse_frequency_1;
int pulse_frequency_2;
struct stepping_motor ST_M1={1},ST_M2={1};
int First_1=1, First_2=1;

void Veer_init(void)
{ 
  GPIO_InitTypeDef  GPIO_LED; //定义GPIO结构体变量
  	
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE); //使能GPIOB端口的时钟
  	
  GPIO_LED.GPIO_Pin = GPIO_Pin_2|GPIO_Pin_3;		  //LED端口配置
  GPIO_LED.GPIO_Mode = GPIO_Mode_Out_PP;  //推挽输出
  GPIO_LED.GPIO_Speed = GPIO_Speed_2MHz;  //IO口速度为2MHz
  GPIO_Init(GPIOA, &GPIO_LED);			  //根据设定参数初始化GPIOB0
  
  GPIO_ResetBits(GPIOA,GPIO_Pin_2|GPIO_Pin_3);	//GPIOB0输出高电平,初始化LED灭
}

void limit_Init()
{
    TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Disable);
    TIM_ITConfig(TIM2 , TIM_IT_CC1, DISABLE);
    TIM_CCxCmd(TIM2, TIM_Channel_2, TIM_CCx_Disable);
    TIM_ITConfig(TIM2 , TIM_IT_CC2, DISABLE);
    
    
    TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Enable);
    TIM_ITConfig(TIM2 , TIM_IT_CC1, ENABLE);
    CR1=1000;
    while(Key_GetNum()!=1);
    TIM_CCxCmd(TIM2, TIM_Channel_2, TIM_CCx_Enable);
    TIM_ITConfig(TIM2 , TIM_IT_CC2, ENABLE);
    CR2=1000;
    while(Key_GetNum()!=2);
}

void reset_ST_M(Input *I)
{
    struct stepping_motor *ST_M;
    if(I->ID==0){ST_M = &ST_M1;First_1=0;}
    else if(I->ID==1){ST_M = &ST_M2;First_2=0;}
    ST_M->bushu = 0;
    ST_M->Num = 0;
    ST_M->X_now = 0;
    ST_M->motor_EN=1;
}

    
void Trapezoidal_act(Input *I)
{
    if(I->ID==0&&First_1==0&&ST_M1.motor_EN==1){
    First_1=1;
    TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Enable);
    TIM_ITConfig(TIM2 , TIM_IT_CC1, ENABLE);
        if(I->X < 0){I->X=-I->X;GPIO_ResetBits(GPIOA,GPIO_Pin_2);}
        else GPIO_SetBits(GPIOA,GPIO_Pin_2);
     calculate_location(I);
    }
    if(I->ID==1&&First_2==0&&ST_M2.motor_EN==1){
    First_2=1;
    TIM_CCxCmd(TIM2, TIM_Channel_2, TIM_CCx_Enable);
    TIM_ITConfig(TIM2 , TIM_IT_CC2, ENABLE);
        if(I->X < 0){I->X=-I->X;GPIO_ResetBits(GPIOA,GPIO_Pin_3);}
        else GPIO_SetBits(GPIOA,GPIO_Pin_3);
     calculate_location(I);
    }
    if(ST_M1.motor_EN==1 || ST_M2.motor_EN==1) now_velocity(I);
}

void calculate_location(Input *I)//加速度，减速度，最大速度，距离，百万级数值
{
    I->X = I->X/ 360;
    
    struct stepping_motor *ST_M;
    if(I->ID==0)ST_M = &ST_M1;
    else if(I->ID==1)ST_M = &ST_M2;
    
    ST_M->X_restrictive = I->Vt_MAX * I->Vt_MAX / (2 * I->add);
    ST_M->X_add = I->cut * I->X / (I->add + I->cut);
    if (ST_M->X_add < ST_M->X_restrictive)
    {
        ST_M->shape = 0;
        ST_M->X_cut = I->X - ST_M->X_add;
    }
    else if (ST_M->X_add > ST_M->X_restrictive)
    {
        ST_M->shape = 1;
        ST_M->X_add = ST_M->X_restrictive;
        ST_M->X_cut = ST_M->X_add * (I->add / I->cut);
        ST_M->X_constant_speed = I->X - ST_M->X_cut - ST_M->X_add;
    }
    
    I->add = I->add/A_1000X; I->cut = I->cut/A_1000X; I->Vt_MAX = I->Vt_MAX/A_1000X;
}

//0.3加速度放大10，速度3放大1000，路程与上函数同理*1000*1000        
//输入后加速度为正常值，因为时间放大了1000，所以再计算加减速度段时级数为1000，所以要对齐。
//在计算X_now时Vt的1000级乘Num的1000级，变为百万级，所以与初始化的百万级对齐
int now_velocity(Input *I)//加速度，最大速度，距离
{
    
    struct stepping_motor *ST_M;
    if(I->ID==0){ST_M = &ST_M1;}
    else if(I->ID==1){ST_M = &ST_M2;}
    
    if (ST_M->shape == 1)
    {
        if (ST_M->X_add >= ST_M->X_now)
        {
            ST_M->Vt = I->add * ST_M->Num / A_1000X;//1000倍
            ST_M->last_Num_yun = ST_M->Num;                        
            ST_M->state = 0;
            location(I);
        }
        else if (ST_M->X_constant_speed + ST_M->X_add >= ST_M->X_now && ST_M->X_now > ST_M->X_add)
        {
            ST_M->Vt = I->Vt_MAX;
            ST_M->last_Num_cut = ST_M->Num;
            ST_M->state = 1;
            location(I);
        }
        else if (ST_M->X_now > (ST_M->X_constant_speed + ST_M->X_add) && ST_M->X_now <= I->X)
        {
            ST_M->Vt = I->Vt_MAX - I->cut * (ST_M->Num - ST_M->last_Num_cut) / A_1000X;
            ST_M->state = 2;
            location(I);
        }
        else if (I->X  <= ST_M->X_now)
        {
            ST_M->Vt = 0;
        }
    }
    else if (ST_M->shape == 0)
    {
        if (ST_M->X_add >= ST_M->X_now)
        {
            ST_M->Vt = I->add * ST_M->Num / A_1000X;
            ST_M->last_Num_yun = ST_M->Num;
            ST_M->Last_Vt_add = ST_M->Vt;
            ST_M->state = 0;
            location(I);
        }
        else if (ST_M->X_now > ST_M->X_add && ST_M->X_now <= I->X)
        {
            ST_M->Vt = ST_M->Last_Vt_add - I->cut * (ST_M->Num - ST_M->last_Num_yun) / A_1000X;
            ST_M->state = 3;
            location(I);
        }
        else if (I->X <= ST_M->X_now)
        {
            ST_M->Vt = 0;
        }
    }
    
    if (ST_M->bushu >= I->X/1000*6400/1000&&ST_M->Vt==0){
        ST_M->motor_EN=0;
        if(I->ID==0){TIM_ITConfig(TIM2 , TIM_IT_CC1, DISABLE);TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Disable);pulse_frequency_1=0;}
        if(I->ID==1){TIM_ITConfig(TIM2 , TIM_IT_CC2, DISABLE);TIM_CCxCmd(TIM2, TIM_Channel_2, TIM_CCx_Disable);pulse_frequency_2=0;}
        return 0;
    }
    return 0; 
}

int transform_pulse_1()//transform转换
{
    //42步进电机，16细分下
    pulse_frequency_1 = 4000000 / (ST_M1.Vt * 3200/A_1000X);
    return pulse_frequency_1;
}

int transform_pulse_2()//transform转换
{
    //42步进电机，16细分下
    pulse_frequency_2 = 4000000 / (ST_M2.Vt * 3200/A_1000X);
    return pulse_frequency_2;
}

void location(Input *I)//实时目标位置(计算)Vt_n为1000级，Num1000级，相乘为百万级与初始化的百万级对应
{
    struct stepping_motor *ST_M;
    if(I->ID==0)ST_M = &ST_M1;
    else if(I->ID==1)ST_M = &ST_M2;
    
    ST_M->X_now = ST_M->bushu*1000*1000/6400;
}

/**
  * 函    数：中断函数
  * 参    数：无
  * 返 回 值：无
  *Tim2：输出频率
  *Tim3：记录时间
  */

void TIM2_IRQHandler(void)//定时器比较中断
{
    if (TIM_GetITStatus(TIM2, TIM_IT_CC1) == SET) //左前
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_CC1);
        TIM = TIM_GetCapture1(TIM2);
        TIM_SetCompare1(TIM2, TIM + transform_pulse_1()+CR1); \
        if(ST_M1.Vt!=0)ST_M1.bushu++;
    }
    if (TIM_GetITStatus(TIM2, TIM_IT_CC2) == SET) //右前
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_CC2);
        TIM = TIM_GetCapture2(TIM2);
        TIM_SetCompare2(TIM2, TIM + transform_pulse_2()+CR2);
        if(ST_M2.Vt!=0)ST_M2.bushu++;
    }
}

void TIM3_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM3, TIM_IT_Update) == SET)		//判断是否是TIM2的更新事件触发的中断
	{
        if(ST_M1.motor_EN==1)ST_M1.Num++;												
        if(ST_M2.motor_EN==1)ST_M2.Num++;//Num为时间的1000倍
		TIM_ClearITPendingBit(TIM3, TIM_IT_Update);			//清除TIM2更新事件的中断标志位
															//中断标志位必须清除
															//否则中断将连续不断地触发，导致主程序卡死
	}
}
