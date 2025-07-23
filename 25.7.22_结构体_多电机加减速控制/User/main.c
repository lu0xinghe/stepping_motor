#include "stm32f10x.h"                  // Device header
#include "Delay.h" 
#include "Key.h"
#include "OLED.h"
#include "Timer.h"
#include "PWM.h"
#include "Serial.h"
#include "Trapezoidal_drive.h" 

extern struct stepping_motor ST_M1;
extern struct stepping_motor ST_M2;

Input Input1={0,1,1,1,90},Input2={1,1,1,1,-360};
Input *I_1 = &Input1;
Input *I_2 = &Input2;

int main(void)
{
	/*模块初始化*/
	Serial_Init();
    Key_Init();

    Veer_init();
	PWM_Init();
    
    
    limit_Init();
    
    Delay_ms(1000);
    Timer_Init();
	while (1)
	{
        Trapezoidal_act(I_2);
        Trapezoidal_act(I_1);
	}
}
