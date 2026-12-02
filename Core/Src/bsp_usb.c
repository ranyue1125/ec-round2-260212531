#include "bsp_usb.h"
#include "usbd_cdc_if.h" // CubeMX 生成的 USB 发送头文件
#include "bsp_traj.h"
#include "bsp_mpu6050.h"


uint8_t CRC8_Calc(uint8_t *buf, uint16_t len) {
    uint8_t crc = 0x00;
    while (len--) {//没到0，意味还有数据没算完
        crc ^= *buf++;//异或
        for (int i = 0; i < 8; i++) {//8位数据
            if (crc & 0x80) crc = (crc << 1) ^ 0x07;
            else crc <<= 1;
        }
    }
    return crc;
}

// 核心：发送状态帧
void Send_Status_Frame(void) {
    uint8_t tx_buf[23]; // 固定 23 字节
    
    tx_buf[0] = 0xA5;   // 帧头
    tx_buf[1] = 0x10;   // 类型：状态上报
    tx_buf[2] = 19;     // 载荷长度
    
    // 1. 填入四个轴的实际角度 (int16, 0.1度)
    int16_t temp;//方便小数转整数
    for (int i = 0; i < 4; i++) {
        temp = (int16_t)(current_angle[i] * 10.0f); //协议规定角度
        tx_buf[3 + i*2] = temp & 0xFF;          // 低字节（0xFF：1111 1111，从而保留8位）
        tx_buf[4 + i*2] = (temp >> 8) & 0xFF;   // 高字节（因为int16_t占两个字节）
    }
    
    // 2. 填入四个轴的目标角度
    for (int i = 0; i < 4; i++) {
        temp = (int16_t)(target_angle[i] * 10.0f); 
        tx_buf[11 + i*2] = temp & 0xFF;
        tx_buf[12 + i*2] = (temp >> 8) & 0xFF;
    }
    
    // 3. 填入俯仰角
    temp = (int16_t)(pitch_angle * 10.0f);
    tx_buf[19] = temp & 0xFF;
    tx_buf[20] = (temp >> 8) & 0xFF;
    
    // 4. 填入状态位
    uint8_t status = 0x00;//默认所有状态都正常（0000 0000）
    if (limit_flag == 1) status |= (1 << 2);     // bit2: 故障态（触发了限位）（0000 0100）
    if (mpu6050_error_flag == 1) status |= (1 << 4); // bit4: PC传感器失效（0001 0000）
    tx_buf[21] = status;//第21格填状态位
    
    // 5. 计算 CRC8校检码 (前 22 字节)
    tx_buf[22] = CRC8_Calc(tx_buf, 22);
    
    // 6. 通过 USB 发送（非阻塞）
    CDC_Transmit_FS(tx_buf, 23);
}