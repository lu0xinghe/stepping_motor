#include <math.h>
#include <stdio.h>
#include "Coordinate calculation.h"
#include "stm32f10x.h" 

#define plotting_scale 3.67//在1000mm距离下，1mm*3.67等于1像素

extern int Co_data[4][2];
extern int Key_4;

float Angle_XY[4][2];
float Angle_K[4];

float X_Y[256][2];//XY两位坐标，分辨率255，最后一位标志位结束
float angle[2];

int locate_K()
{
    if(Key_4 == 1){
            for(int i=0;i<4;i++)//计算出矩形的4顶端坐标反解的两轴角度坐标，并计算斜率
            {
                float X_Y[2];
                int j=i;
                if(j==3)j=-1;
                Angle_K[i]=(float)(Co_data[j+1][1]-Co_data[i][1])/(float)(Co_data[j+1][0]-Co_data[i][0]);
                X_Y[0]=(float)Co_data[i][0]*plotting_scale;
                X_Y[1]=(float)Co_data[i][1]*plotting_scale;
                Co_Ca(X_Y);
                Angle_XY[i][0]=X_Y[0]*180/PI;
                Angle_XY[i][1]=X_Y[1]*180/PI;
            }
            
            printf("%f,%f ",Angle_XY[0][0],Angle_XY[0][1]);
            printf("%f,%f ",Angle_XY[1][0],Angle_XY[1][1]);
            printf("%f,%f ",Angle_XY[2][0],Angle_XY[2][1]);
            printf("%f,%f ",Angle_XY[3][0],Angle_XY[3][1]);       
            printf("%f,%f,%f,%f\r\n",Angle_K[0],Angle_K[1],Angle_K[2],Angle_K[3]);         
            NVIC_DisableIRQ(USART1_IRQn);
            Key_4=0;
            return 1;
    }
    return 0;
}

void Co_Ca(float *xy)
{
    float angle_A=0,angle_B=0,exc_z=0;
    
    if(xy[0]>0)
    {
        exc_z = sqrt(H*H+xy[0]*xy[0]);
        angle_A = atan(xy[0]/H);
        angle_B = acos(R/exc_z);
        angle[0] = angle_A + angle_B - PI/2;
    }
    else if(xy[0]<0)
    {
        exc_z = sqrt(H*H+xy[0]*xy[0]);
        angle_A = atan(xy[0]/H);
        angle_B = acos(R/exc_z);
        angle[0] = PI/2 - angle_A + angle_B;
    }
    
    angle[1] = atan(xy[1]/H);
    
    if(angle[0]>PI)angle[0]=PI; else if(angle[0]<-PI)angle[0]=-PI;
    if(angle[1]>PI)angle[1]=PI; else if(angle[1]<-PI)angle[1]=-PI;
    
    xy[0] = angle[0];
    xy[1] = angle[1];
}
