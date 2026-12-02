#include "bsp_mpu6050.h"
#include "stm32f1xx_hal.h"
#include <math.h>
#include <stdint.h>

extern I2C_HandleTypeDef hi2c1; // 声明外部 I2C 句柄

float pitch_angle = 0.0f;
uint8_t mpu6050_error_flag = 0; // 0正常，1故障

float gx = 0.0f;
static float gyro_bias = 0.0f;//陀螺仪零偏

// 1. 初始化（检查是不是正品 MPU6050）
uint8_t MPU6050_Init(void) {
    uint8_t check;
    uint8_t data = 0x00;
    
    // 读 WHO_AM_I 寄存器 (0x75)
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x75, 1, &check, 1, 100) != HAL_OK) {
        return 0; // 读失败，可能是没接好
    }
    if (check != 0x68) {
        return 0; // 芯片型号不对
    }
    
    // 唤醒 MPU6050 (写 0x6B 寄存器的 0 位)
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x6B, 1, &data, 1, 100);
    // 配置陀螺仪量程为 ±2000°/s (FS_SEL=3, 灵敏度16.4)
    uint8_t gyro_config = 0x18; 
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x1B, 1, &gyro_config, 1, 100);
    return 1;
}

// 2. 静止零偏校准（上电静止）
void MPU6050_Calibrate(void) {
    int32_t gyro_sum = 0;
    uint8_t buf[6];
    
    // 连续读 100 次陀螺仪，算平均值
    for (int i = 0; i < 100; i++) {
        HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x43, 1, buf, 6, 100); 
        // 0x43是陀螺仪起始地址
        int16_t gx_raw = (int16_t)((buf[0] << 8) | buf[1]); // X轴陀螺仪
        gyro_sum += gx_raw;
        HAL_Delay(5);
    }
    gyro_bias = gyro_sum / 100.0f; // 算出静止时的零偏（静止时它不应该为0）
}

// ================= 实时更新（1ms 中断里调用）=================
void MPU6050_Update(void) {
    uint8_t buf[12]; // 加速度和陀螺仪
    
    // 从 0x3B 开始，连读 12 个字节（6个加速度 + 6个陀螺仪）
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3B, 1, buf, 12, 10) != HAL_OK) {
        mpu6050_error_flag = 1;//通信失败
        return;
    }
    mpu6050_error_flag = 0;//通信正常
    
    
    
    
    
    
    int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t gx_raw = (int16_t)((buf[8]<<8)|buf[9]);
    gx=(gx_raw-gyro_bias)/16.4f;


    static float pitch_g=0.0f;//保留上一次的值
    pitch_g = pitch_g + gx*0.001f;
    float pitch_a = atan2(ay, az)/3.1415927f*180.0f;

    pitch_angle=0.95238f*pitch_g+0.04762f*pitch_a;
    
    
}