#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "semphr.h"

// MPU6050 硬件 I2C 地址 (AD0接地为0x68，HAL库需要左移1位)
#define MPU6050_ADDR (0x68 << 1)

// MPU6050 内部寄存器地址
#define SMPLRT_DIV_REG   0x19
#define CONFIG_REG       0x1A
#define GYRO_CONFIG_REG  0x1B
#define ACCEL_CONFIG_REG 0x1C
#define ACCEL_XOUT_H_REG 0x3B
#define PWR_MGMT_1_REG   0x6B
#define WHO_AM_I_REG     0x75

// ================= 卡尔曼滤波器结构体 =================
typedef struct {
    float Q_angle;
    float Q_bias;
    float R_measure;
    float angle;
    float bias;
    float P[2][2];
} Kalman_t;

// ================= 姿态与原始数据结构体 =================
typedef struct {
    int16_t Accel_X_RAW;
    int16_t Accel_Y_RAW;
    int16_t Accel_Z_RAW;
    int16_t Gyro_X_RAW;
    int16_t Gyro_Y_RAW;
    int16_t Gyro_Z_RAW;
    int16_t Temp_RAW;
    
    // 经过卡尔曼滤波解算后的姿态角
    float Kalman_Pitch;
    float Kalman_Roll;
    float Kalman_Yaw;
} MPU6050_t;

extern MPU6050_t MPU6050_Data;
extern SemaphoreHandle_t MPU6050_Mutex; // FreeRTOS 互斥锁句柄

// 函数声明
uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c);
void MPU6050_Read_All(I2C_HandleTypeDef *hi2c);
void Kalman_Init(Kalman_t *Kalman);
float Kalman_GetAngle(Kalman_t *Kalman, float newAngle, float newRate, float dt);

#endif
