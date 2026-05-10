#ifndef __MPU6050_H__
#define __MPU6050_H__

#include "main.h"
//宏定义
#define GYRO_TRUST 0.98f
#define ACCEL_TRUST 0.02f

//参数声明
extern int16_t accel_raw_x, accel_raw_y, accel_raw_z;
extern uint16_t temp_raw;
extern int16_t gyro_raw_x, gyro_raw_y, gyro_raw_z;

extern float accel_x, accel_y, accel_z;
extern float gyro_x, gyro_y, gyro_z;
extern float temperature;

extern int32_t accel_x_raw_offset, accel_y_raw_offset, accel_z_raw_offset;
extern int32_t gyro_x_raw_offset, gyro_y_raw_offset, gyro_z_raw_offset;
extern float accel_x_offset, accel_y_offset, accel_z_offset;
extern float gyro_x_offset, gyro_y_offset, gyro_z_offset;

extern float x_roll, y_pitch;
extern float dt;

//函数定义
void MPU6050_Init(void);
void MPU6050_Calibrate(void);
void MPU6050_process(void);
void MPU6050_OLED_Show(float ax,float ay,float az,float gx,float gy,float gz);
void MPU6050_Cal_pose(float *roll,float *pitch);

#endif