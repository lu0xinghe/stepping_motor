#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Timer.h"
#include "PWM.h"
#include "Serial.h"
#include "Trapezoidal_drive.h" 

extern struct stepping_motor ST_M1;
extern int Num;
Input Input1={0,1,1,2,45},Input2={1,1,1,2,90};
Input *I_1 = &Input1;
Input *I_2 = &Input2;

int main(void)
{
	/*模块初始化*/
	Serial_Init();

    calculate_location(I_1);//该函数所有需要参数*1000*1000 ,0.5,0.5,5圈每秒,10圈
    calculate_location(I_2);
    //定时中断初始化
	PWM_Init();
    Timer_Init();
	while (1)
	{
        now_velocity(I_1);//0.3加速度放大10，速度3放大1000，路程与上函数同理*1000*1000
        //输入后加速度为正常值，因为时间放大了1000，所以再计算加减速度段时级数为1000，所以要对齐。
        //在计算X_now时Vt的1000级乘Num的1000级，变为百万级，所以与初始化的百万级对齐
        now_velocity(I_2);
        
        printf("%d,%d\r\n",ST_M1.bushu,Num);
	}
}
