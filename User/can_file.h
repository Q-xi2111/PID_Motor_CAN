#ifndef __CAN_FILE_H__
#define __CAN_FILE_H__

#include "main.h"
#include "can.h"
#include "gpio.h"
#include "Serial.h"

#define M3058_ID 0x200      //电机的标识,一般只用4个
#define GM6020_ID 0x1FF      

#define M3058_Moderating_ratio 19.0f    //减速比，用于计算减速箱的转速 n°/s
#define M2006_Moderating_ratio 36.0f

typedef struct{
    int16_t angle_speed;                //记录电机的转速，rpm/min
    uint16_t angle;                     //记录电机转过的角度，注意范围为0~8191,对应360°
    int16_t electric_current;           //记录电流的大小，单位：mA
    uint8_t Temp;                       //记录温度，单位：摄氏度
}Motor_Data;

// 滤波器编号，比如CAN_FILTER(5),代表的值是5<<3
#define CAN_FILTER(x) ((x) << 3)

// 接收队列选择
#define CAN_FIFO_0 (0 << 2)
#define CAN_FIFO_1 (1 << 2)

// 标准帧或扩展帧
#define CAN_STDID (0 << 1)
#define CAN_EXTID (1 << 1)

// 数据帧或遥控帧
#define CAN_DATA_TYPE (0 << 0)
#define CAN_REMOTE_TYPE (1 << 0)



void CAN_Filter_Mask_Config(CAN_HandleTypeDef *hcan, uint8_t object_Para, uint32_t ID, uint32_t Mask_ID);   //掩码配置

uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length);    //发送标准数据帧

void CAN_control_motor(CAN_HandleTypeDef *hcan,uint16_t motor_ID,int16_t motor1,int16_t motor2,int16_t motor3,int16_t motor4);

void CANInit(CAN_HandleTypeDef *hcan);

void motor_data_send(Motor_Data * data);
#endif
