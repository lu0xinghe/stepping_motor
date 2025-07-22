#include "stm32f10x.h" 
#include "Trapezoidal_drive.h"
#include "Timer.h"
#include "PWM.h"
#include "McNamara_control.h"

int Num, TIM;			//定义在定时器中断里自增的变量
int Vt = 0, a = 0, pulse_frequency, X, X_now = 0, last_Num_cut, last_Num_yun, Last_Vt_add;//pulse脉冲 frequency频率 a加速度mm/s
int now_velocity(int add, int cut, int Vt, int X);//当前速度

int bushu=0;

long X_restrictive = 0, X_add = 0, X_cut = 0, X_constant_speed;
int shape = 0, state=0;//0为三角形，1为梯形

float input[4]={0},output[4]={0};


void calculate_location(long add, long cut, long long Vt_MAX, long long X)//加速度，减速度，最大速度，距离，百万级数值
{
    X_restrictive = Vt_MAX * Vt_MAX / (2 * add);
    X_add = cut * X / (add + cut);
    if (X_add < X_restrictive)
    {
        shape = 0;
        X_cut = X - X_add;
    }
    else if (X_add > X_restrictive)
    {
        shape = 1;
        X_add = X_restrictive;
        X_cut = X_add * (add / cut);
        X_constant_speed = X - X_cut - X_add;
    }
}

int now_velocity(int add, int cut, int Vt_MAX, int X)//加速度，最大速度，距离
{
    if (bushu >= X/100000*6400/10){
        TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Disable);
        Vt = 0;
        return 0;
    }
    if (shape == 1)
    {
        if (X_add >= X_now)
        {
            Vt = add * Num / 10;//1000倍
            last_Num_yun = Num;
            state = 0;
            location(0, add, state);
        }
        else if (X_constant_speed + X_add >= X_now && X_now > X_add)
        {
            Vt = Vt_MAX;
            last_Num_cut = Num;
            state = 1;
            location(Vt_MAX, 0, state);
        }
        else if (X_now > (X_constant_speed + X_add) && X_now <= X)
        {
            Vt = Vt_MAX - cut * (Num - last_Num_cut) / 10;
            state = 2;
            location(Vt_MAX, -cut, state);
        }
        else if (X  <= X_now)
        {
            TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Disable);
            Vt = 0;
        }
    }
    else if (shape == 0)
    {
        if (X_add >= X_now)
        {
            Vt = add * Num / 10;
            last_Num_yun = Num;
            Last_Vt_add = Vt;
            state = 0;
            location(0, add, state);
        }
        else if (X_now > X_add && X_now <= X)
        {
            Vt = Last_Vt_add - cut * (Num - last_Num_yun) / 10;
            state = 3;
            location(Last_Vt_add, -cut, state);
        }
        else if (X - 0.01 <= X_now)
        {
            TIM_CCxCmd(TIM2, TIM_Channel_1, TIM_CCx_Disable);
            Vt = 0;
        }
    }
    return 0; 
}

int transform_pulse()//transform转换
{
    //42步进电机，16细分下
    Kinematics_Inverse(input,output);
    pulse_frequency = 1000000 / (Vt * 3200/1000+1);
    return pulse_frequency;
}

void location(float Vt_n, float a,int state)//实时目标位置(计算)Vt_n为1000级，Num1000级，相乘为百万级与初始化的百万级对应
{
    if (state == 0)
        X_now = a * Num * Num / 10 / 2;
    if (state == 1)
        X_now = Vt_n * (Num - last_Num_yun) + X_add;
    if (state == 2)
        X_now = Vt_n * (Num - last_Num_cut) + a * (Num - last_Num_cut) * (Num - last_Num_cut) / 10 / 2 + X_add + X_constant_speed;
    if (state == 3)
        X_now = Vt_n * (Num - last_Num_yun) + a * (Num - last_Num_yun) * (Num - last_Num_yun) / 10 / 2 + X_add + X_constant_speed;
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
    if (TIM_GetITStatus(TIM2, TIM_IT_CC1) == SET)
    {  
        TIM_ClearITPendingBit(TIM2, TIM_IT_CC1);
        TIM = TIM_GetCapture1(TIM2);
        TIM_SetCompare1(TIM2, TIM + transform_pulse());
        if(Vt!=0)bushu++;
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
