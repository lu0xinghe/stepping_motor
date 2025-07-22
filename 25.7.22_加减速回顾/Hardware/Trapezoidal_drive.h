#ifndef __Trapezoidal_drive_H
#define __Trapezoidal_drive_H

int now_velocity(int add, int cut, int Vt_MAX, int X);
int transform_pulse(void);//确定频率
void location(float Vt_n,float a, int state);//确定位置
void calculate_location(long add, long cut, long long Vt_MAX, long long X);//计算步长

#endif
