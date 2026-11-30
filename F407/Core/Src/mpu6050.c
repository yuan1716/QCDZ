#include "mpu6050.h"

MPU6050_t MPU6050_Data;
SemaphoreHandle_t MPU6050_Mutex = NULL;

/**
 * @brief  初始化 MPU6050
 * @param  hi2c: I2C 句柄 (如 &hi2c1)
 * @retval 0: 成功, 1: 失败 (未检测到设备)
 */
uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c) 
{
    uint8_t check;
    uint8_t data;

    // 1. 创建 FreeRTOS 互斥锁（确保多任务读取数据不冲突）
    if (MPU6050_Mutex == NULL) {
        MPU6050_Mutex = xSemaphoreCreateMutex();
    }

    // 2. 检查 WHO_AM_I 寄存器 (默认应该返回 0x68)
    HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, WHO_AM_I_REG, 1, &check, 1, 1000);
    
    if (check == 0x68) 
    {
        // 唤醒传感器 (写 0 到电源管理寄存器 1)
        data = 0x00;
        HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, PWR_MGMT_1_REG, 1, &data, 1, 1000);
        
        // 配置采样率 (1kHz)
        data = 0x07;
        HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, SMPLRT_DIV_REG, 1, &data, 1, 1000);
        
        // 配置陀螺仪满量程范围 ±500 °/s
        data = 0x08;
        HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, GYRO_CONFIG_REG, 1, &data, 1, 1000);
        
        // 配置加速度计满量程范围 ±4g
        data = 0x08;
        HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, ACCEL_CONFIG_REG, 1, &data, 1, 1000);
        
        return 0; // 成功
    }
    return 1; // 失败
}

/**
 * @brief  连续读取 MPU6050 的 14 个字节原始数据
 * @param  hi2c: I2C 句柄
 */
void MPU6050_Read_All(I2C_HandleTypeDef *hi2c) 
{
    uint8_t rec_data[14];

    // 连续读取从 0x3B (ACCEL_XOUT_H) 开始的 14 个字节
    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, rec_data, 14, 1000) == HAL_OK) 
    {
        // 获取互斥锁，保护全局姿态结构体
        if (xSemaphoreTake(MPU6050_Mutex, portMAX_DELAY) == pdTRUE) 
        {
            // 数据移位拼接 (高 8 位与低 8 位组合)
            MPU6050_Data.Accel_X_RAW = (int16_t)(rec_data[0] << 8 | rec_data[1]);
            MPU6050_Data.Accel_Y_RAW = (int16_t)(rec_data[2] << 8 | rec_data[3]);
            MPU6050_Data.Accel_Z_RAW = (int16_t)(rec_data[4] << 8 | rec_data[5]);
            
            MPU6050_Data.Temp_RAW    = (int16_t)(rec_data[6] << 8 | rec_data[7]);
            
            MPU6050_Data.Gyro_X_RAW  = (int16_t)(rec_data[8] << 8 | rec_data[9]);
            MPU6050_Data.Gyro_Y_RAW  = (int16_t)(rec_data[10] << 8 | rec_data[11]);
            MPU6050_Data.Gyro_Z_RAW  = (int16_t)(rec_data[12] << 8 | rec_data[13]);
            
            // 释放互斥锁
            xSemaphoreGive(MPU6050_Mutex);
        }
    }
}

// ================= 卡尔曼滤波核心算法 =================
void Kalman_Init(Kalman_t *Kalman) {
    Kalman->Q_angle = 0.001f;
    Kalman->Q_bias = 0.003f;
    Kalman->R_measure = 0.03f;
    Kalman->angle = 0.0f;
    Kalman->bias = 0.0f;
    Kalman->P[0][0] = 0.0f;
    Kalman->P[0][1] = 0.0f;
    Kalman->P[1][0] = 0.0f;
    Kalman->P[1][1] = 0.0f;
}

float Kalman_GetAngle(Kalman_t *Kalman, float newAngle, float newRate, float dt) {
    // 1. 预测当前角度
    float rate = newRate - Kalman->bias;
    Kalman->angle += dt * rate;

    // 2. 更新误差协方差矩阵
    Kalman->P[0][0] += dt * (dt * Kalman->P[1][1] - Kalman->P[0][1] - Kalman->P[1][0] + Kalman->Q_angle);
    Kalman->P[0][1] -= dt * Kalman->P[1][1];
    Kalman->P[1][0] -= dt * Kalman->P[1][1];
    Kalman->P[1][1] += Kalman->Q_bias * dt;

    // 3. 计算卡尔曼增益
    float S = Kalman->P[0][0] + Kalman->R_measure;
    float K[2];
    K[0] = Kalman->P[0][0] / S;
    K[1] = Kalman->P[1][0] / S;

    // 4. 计算最优角度
    float y = newAngle - Kalman->angle;
    Kalman->angle += K[0] * y;
    Kalman->bias += K[1] * y;

    // 5. 更新协方差矩阵
    float P00_temp = Kalman->P[0][0];
    float P01_temp = Kalman->P[0][1];
    Kalman->P[0][0] -= K[0] * P00_temp;
    Kalman->P[0][1] -= K[0] * P01_temp;
    Kalman->P[1][0] -= K[1] * P00_temp;
    Kalman->P[1][1] -= K[1] * P01_temp;

    return Kalman->angle;
}
