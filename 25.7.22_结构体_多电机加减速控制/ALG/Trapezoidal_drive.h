#ifndef __Trapezoidal_drive_H
#define __Trapezoidal_drive_H

#define A_1000XX 1000*1000
#define A_1000X 1000

typedef struct {
    int ID;
    
    long add;     
    long cut;    
    long long Vt_MAX;
    long long X;         
}Input;

struct stepping_motor{
    
    int Vt;
    int X_now;
    int bushu;
    
    int last_Num_cut;
    int last_Num_yun;
    int Last_Vt_add;
    
    int X_restrictive;
    int X_add;
    int X_cut;
    int X_constant_speed;
    
    int shape;
    int state;
}; 

int now_velocity(Input *I);
int transform_pulse(void);//确定频率
void location(float Vt_n,float a, int state,Input *I);//确定位置
void calculate_location(Input *I);//计算步长

#endif
