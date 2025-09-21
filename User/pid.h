#ifndef __PID_H__
#define __PID_H__

#include "stdint.h"
#include "main.h"
#include "can.h"
#include "gpio.h"
#include "can_file.h"
#include "Serial.h"

/*
 *关于实现电机定角度控制的思考：
 *1.关于实际值的获取在can中得到（驱动电机成功之后学习can接收中断，进行数据的解析） 完成
 *2.使用串口发送数据给电脑（发送DMA），之前的DMA串口通信可以实验一下     完成
 *3.在完成测试程序加实际值之后，就可以开始
*/

typedef struct{
    float kp;
    float ki;
    float kd;
    float I_Max;                                //最大积分项

    int16_t target,actual,out;
    float cur_error,pre_error,ErrorInt;         //当前误差，上一次误差，误差积分
    int16_t Out_Max,Out_Min;   
}PID_t;

void Outer_loction_loop();
void Inner_velocity_loop();


#endif

