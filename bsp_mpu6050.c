#include "bsp_mpu6050.h"
#include "stm32f1xx_hal.h"

extern I2C_HandleTypeDef hi2c1; // 声明外部 I2C 句柄

float pitch_angle = 0.0f;
uint8_t mpu6050_error_flag = 0; // 0正常，1故障
static float accel_bias = 0.0f; // 零偏校准值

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
    return 1;
}

// 2. 静止零偏校准（上电必须静止不动！）
void MPU6050_Calibrate(void) {
    int16_t raw_accel[3];
    int32_t sum = 0;
    
    // 连续读 50 次取平均，每次稍微延时一下
    for (int i = 0; i < 50; i++) {
        uint8_t buf[6];
        HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3B, 1, buf, 6, 100);
        // 提取 Y 轴加速度 (高低字节合并)
        raw_accel[1] = (int16_t)((buf[2] << 8) | buf[3]); 
        sum += raw_accel[1];
        HAL_Delay(10);
    }
    accel_bias = sum / 50.0f; // 算出的偏差值
}

// 3. 实时更新姿态与故障检测
void MPU6050_Update(void) {
    uint8_t buf[6];
    int16_t ay;
    
    // 读 0x3B 开始的 6 个字节，如果超时或NAK，直接进故障
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3B, 1, buf, 6, 10) != HAL_OK) {
        mpu6050_error_flag = 1; // 通信失败，置位故障！
        return;
    }
    
    mpu6050_error_flag = 0; // 通信正常
    
    // 算 Y 轴加速度并减去零偏
    ay = (int16_t)((buf[2] << 8) | buf[3]);
    
    // 简化的物理计算：加速度转角度 (范围大概正负 90 度)
    // 0.002 是量程换算系数，具体看你初始化的量程
    float accel_g = (ay - accel_bias) / 16384.0f; 
    pitch_angle = asinf(accel_g) * 57.2958f; // 弧度转角度
}