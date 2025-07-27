#include "stm32f10x.h"                  // Device header
#include "Delay.h" 
#include "Key.h"
#include "OLED.h"
#include "Timer.h"
#include "PWM.h"
#include "Serial.h"
#include "Trapezoidal_drive.h"   
#include "Coordinate calculation.h"

extern struct stepping_motor ST_M1;
extern struct stepping_motor ST_M2;

Input Input1={0,1*A_1000XX,1*A_1000XX,1*A_1000XX,90*A_1000XX},Input2={1,1*A_1000XX,1*A_1000XX,1*A_1000XX,90*A_1000XX};//需要定义横轴与纵轴，对应X与Y，这样加速度比值Angle_K与角度才能对应到Iuput
Input *I_1 = &Input1;
Input *I_2 = &Input2;

void locate_90()
{
    
    Trapezoidal_act(I_1);
    Trapezoidal_act(I_2);
}

int main(void)
{
	/*模块初始化*/	Serial_Init();
    Key_Init();

    Veer_init();
	PWM_Init();
    
    
    limit_Init();//步进电机到达限位
    
    while(locate_K()==0);//等待坐标回传与解算
    Timer_Init();
    reset_ST_M(I_1);
    reset_ST_M(I_2);
    while(!(ST_M1.motor_EN == 0 && ST_M2.motor_EN == 0))locate_90();
    ST_M1.motor_EN=1;
    ST_M2.motor_EN=1;
	while (1)
	{   
        update_angle_k();
        Trapezoidal_act(I_1);
        Trapezoidal_act(I_2);
        
	}
}


