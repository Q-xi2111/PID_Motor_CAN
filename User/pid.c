#include"pid.h"


//在串口中实现P,I,D的修改

/*
 *@有两个任务需求：
    *@1.实现电机定速度控制,加入单环pid,PI控制器（防止D项放大噪声）,
    *@2.实现电机的定角度控制，加入双环pid，速度环在里面，位置环在外面，采用P控制器足够了
*/
void Pid_Updata(PID_t * pid)
{   
    pid->pre_error=pid->cur_error;
    pid->cur_error=pid->target-pid->actual;
    /*----进行积分限幅----*/
    if(pid->ki!=0){
        pid->ErrorInt+=pid->cur_error;
        if(pid->ErrorInt >  pid->I_Max) pid->ErrorInt =  pid->I_Max;         
        if(pid->ErrorInt < -pid->I_Max) pid->ErrorInt = -pid->I_Max;
    }else{
        pid->ErrorInt=0;
    }
    pid->out=pid->kp*pid->cur_error+
            pid->ki*pid->ErrorInt+
            pid->kd*(pid->cur_error-pid->pre_error);
    if(pid->out>pid->Out_Max)
        pid->out=pid->Out_Max;
    if(pid->out<pid->Out_Min)
        pid->out=pid->Out_Min;            
}

extern Motor_Data motor_data[4];
PID_t velocity={
    .Out_Max=1000,                      //给定最大为1000，测试电机不超过500°/s
    .Out_Min=-1000,
    .target=60,
    .kp=1.5f,
    .ki=0,
    .kd=0,
    .I_Max=500
};

PID_t location={
    .Out_Max=3000,                      //与电机持平
    .Out_Min=-3000,
    .target=600,
    .kp=0,
    .ki=0,
    .kd=0,
};

/*
 *@速度环，使用Pi控制器
 *@速度环，一开始就可以用于测试
*/
void Inner_velocity_loop(){
    //第一步得到实际值,实际上是旋转角度速度
    velocity.actual=motor_data[0].angle_speed;                  //rps/min
    Pid_Updata(&velocity);                                      //此时更新值
    CAN_control_motor(&hcan1,M3058_ID,velocity.out,0,0,0);      //控制ID为0的数据
}

/*
 *@位置环,使用PD控制器
*/
void Outer_loction_loop(){
    //目标值为0~8191
    location.actual=motor_data[0].angle;
    Pid_Updata(&location);
    /*----如果实际值大于目标值，此时error为负数，传递给速度环，逆时针加速，达到平衡----*/
    velocity.target=location.out;         
}