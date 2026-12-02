#ifndef __BSP_MPU6050_H
#define __BSP_MPU6050_H

#include "main.h"

// MPU6050 地址 (AD0接地为0x68，HAL库要求左移一位)
#define MPU6050_ADDR (0x68 << 1)

// 读取出来的数据
extern float pitch_angle; // 实测俯仰角
extern uint8_t mpu6050_error_flag; // 故障标志位 (1表示故障)

// 函数声明
uint8_t MPU6050_Init(void);
void MPU6050_Calibrate(void);
void MPU6050_Update(void);

#endif