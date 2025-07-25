#include "stm32f10x.h"
#include "math.h"
#include "McNamara_control.h"

#define D_X                     113.8     //底盘Y轴上两轮中心的间距，单位mm
#define D_Y                     85     //底盘X轴上两轮中心的间距
float r_x = 0;
float r_y = 0;

void Kinematics_Init(void)
{
    r_x = D_X/2;
    r_y = D_Y/2;
}

void Kinematics_Inverse(float *input,float *g_bujing)
{

	float v_tx = input[0];
	float v_ty = input[1];
	float omega = input[2];

	g_bujing[0] = v_tx - v_ty - (r_x + r_y) * omega;
	g_bujing[1] = v_tx + v_ty + (r_x + r_y) * omega;
	g_bujing[2] = v_tx + v_ty - (r_x + r_y) * omega;
	g_bujing[3] = v_tx - v_ty + (r_x + r_y) * omega;

}

