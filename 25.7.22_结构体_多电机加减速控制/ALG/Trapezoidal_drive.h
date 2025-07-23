#ifndef __Trapezoidal_drive_H
#define __Trapezoidal_drive_H

#define A_1000XX 1000*1000
#define A_1000X 1000

extern int CR1,CR2;

typedef struct {
    int ID;
    
    long add;     
    long cut;    
    long long Vt_MAX;
    long long X;         
}Input;

struct stepping_motor{
    
    int motor_EN;
    int Num;
    
    int Vt;
    long long X_now;
    long long bushu;
    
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

void Trapezoidal_act(Input *I);
void Veer_init(void);
void limit_Init(void);
int now_velocity(Input *I);
int transform_pulse(void);//确定频率
void location(Input *I);//确定位置
void calculate_location(Input *I);//计算步长

#endif
