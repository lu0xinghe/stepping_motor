#include "stm32f10x.h" 
#include "Trapezoidal_drive.h"
#include "Timer.h"
#include "PWM.h"

int Num, TIM;			//定义在定时器中断里自增的变量

int pulse_frequency_1;
int pulse_frequency_2;

struct stepping_motor ST_M1,ST_M2;

void calculate_location(Input *I)//加速度，减速度，最大速度，距离，百万级数值
{
    I->add = I->add*A_1000XX; I->cut = I->cut*A_1000XX; I->Vt_MAX = I->Vt_MAX*A_1000XX; I->X = I->X*A_1000XX/ 360;
    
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

int now_velocity(Input *I)//加速度，最大速度，距离
{
    struct stepping_motor *ST_M;
    if(I->ID==0)ST_M = &ST_M1;
    else if(I->ID==1)ST_M = &ST_M2;
    
    if (ST_M->bushu >= I->X/1000*6400/1000){
        if(I->ID==0)TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Disable);
        if(I->ID==1)TIM_CCxCmd(TIM2, TIM_Channel_2, TIM_CCx_Disable);
        ST_M->Vt = 0;
        return 0;
    }
    if (ST_M->shape == 1)
    {
        if (ST_M->X_add >= ST_M->X_now)
        {
            ST_M->Vt = I->add * Num / A_1000X;//1000倍
            ST_M->last_Num_yun = Num;
            ST_M->state = 0;
            location(0, I->add, ST_M->state,I);
        }
        else if (ST_M->X_constant_speed + ST_M->X_add >= ST_M->X_now && ST_M->X_now > ST_M->X_add)
        {
            ST_M->Vt = I->Vt_MAX;
            ST_M->last_Num_cut = Num;
            ST_M->state = 1;
            location(I->Vt_MAX, 0, ST_M->state,I);
        }
        else if (ST_M->X_now > (ST_M->X_constant_speed + ST_M->X_add) && ST_M->X_now <= I->X)
        {
            ST_M->Vt = I->Vt_MAX - I->cut * (Num - ST_M->last_Num_cut) / A_1000X;
            ST_M->state = 2;
            location(I->Vt_MAX, -I->cut, ST_M->state,I);
        }
        else if (I->X  <= ST_M->X_now)
        {
            TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Disable);
            ST_M->Vt = 0;
        }
    }
    else if (ST_M->shape == 0)
    {
        if (ST_M->X_add >= ST_M->X_now)
        {
            ST_M->Vt = I->add * Num / A_1000X;
            ST_M->last_Num_yun = Num;
            ST_M->Last_Vt_add = ST_M->Vt;
            ST_M->state = 0;
            location(0, I->add, ST_M->state,I);
        }
        else if (ST_M->X_now > ST_M->X_add && ST_M->X_now <= I->X)
        {
            ST_M->Vt = ST_M->Last_Vt_add - I->cut * (Num - ST_M->last_Num_yun) / A_1000X;
            ST_M->state = 3;
            location(ST_M->Last_Vt_add, -I->cut, ST_M->state,I);
        }
        else if (I->X - 0.01 <= ST_M->X_now)
        {
            TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Disable);
            ST_M->Vt = 0;
        }
    }
    return 0; 
}

int transform_pulse_1()//transform转换
{
    //42步进电机，16细分下
    pulse_frequency_1 = 2000000 / (ST_M1.Vt * 3200/A_1000X);
    return pulse_frequency_1;
}

int transform_pulse_2()//transform转换
{
    //42步进电机，16细分下
    pulse_frequency_2 = 2000000 / (ST_M2.Vt * 3200/A_1000X);
    return pulse_frequency_2;
}

void location(float Vt_n, float a,int state,Input *I)//实时目标位置(计算)Vt_n为1000级，Num1000级，相乘为百万级与初始化的百万级对应
{
    struct stepping_motor *ST_M;
    if(I->ID==0)ST_M = &ST_M1;
    else if(I->ID==1)ST_M = &ST_M2;
    
    if (state == 0)
        ST_M->X_now = a * Num * Num / A_1000X / 2;
    if (state == 1)
        ST_M->X_now = Vt_n * (Num - ST_M->last_Num_yun) + ST_M->X_add;
    if (state == 2)
        ST_M->X_now = Vt_n * (Num - ST_M->last_Num_cut) + a * (Num - ST_M->last_Num_cut) * (Num - ST_M->last_Num_cut) / A_1000X / 2 + ST_M->X_add + ST_M->X_constant_speed;
    if (state == 3)
        ST_M->X_now = Vt_n * (Num - ST_M->last_Num_yun) + a * (Num - ST_M->last_Num_yun) * (Num - ST_M->last_Num_yun) / A_1000X / 2 + ST_M->X_add + ST_M->X_constant_speed;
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
        TIM_SetCompare1(TIM2, TIM + transform_pulse_1()); \
        if(ST_M1.Vt!=0)ST_M1.bushu++;
    }
    if (TIM_GetITStatus(TIM2, TIM_IT_CC2) == SET) //右前
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_CC2);
        TIM = TIM_GetCapture2(TIM2);
        TIM_SetCompare2(TIM2, TIM + transform_pulse_2());
        if(ST_M2.Vt!=0)ST_M2.bushu++;
    }
    if (TIM_GetITStatus(TIM2, TIM_IT_CC3) == SET) //右后
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_CC3);
    }
    if (TIM_GetITStatus(TIM2, TIM_IT_CC4) == SET) //左后
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_CC4);
    }
}

void TIM3_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM3, TIM_IT_Update) == SET)		//判断是否是TIM2的更新事件触发的中断
	{
		Num ++;												//Num为时间的1000倍
		TIM_ClearITPendingBit(TIM3, TIM_IT_Update);			//清除TIM2更新事件的中断标志位
															//中断标志位必须清除
															//否则中断将连续不断地触发，导致主程序卡死
	}
}
