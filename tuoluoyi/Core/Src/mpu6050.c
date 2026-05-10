#include "mpu6050.h"
#include "stdio.h"
#include "i2c.h"
#include "oled.h"
#include "math.h"

//------------------------参数定义----------------------------//
static uint8_t MPU_Data[] = {0X00, 0X00,0X00, 0X00,0X00, 0X00,0X00, 0X00,0X00, 0X00,0X00, 0X00,0X00, 0X00};
static uint8_t preg1_Data  = 0x3B;
int16_t accel_raw_x, accel_raw_y, accel_raw_z;
uint16_t temp_raw;
int16_t gyro_raw_x, gyro_raw_y, gyro_raw_z;

float accel_x, accel_y, accel_z;
float gyro_x, gyro_y, gyro_z;
float temperature;

// 校准参数
int32_t accel_x_raw_offset=0;
int32_t accel_y_raw_offset=0;
int32_t accel_z_raw_offset=0;
int32_t gyro_x_raw_offset=0;
int32_t gyro_y_raw_offset=0;
int32_t gyro_z_raw_offset=0;

float accel_x_offset, accel_y_offset, accel_z_offset;
float gyro_x_offset, gyro_y_offset, gyro_z_offset;

//------------------------函数定义----------------------------//

//MPU6050初始化函数
void MPU6050_Init(void)
{
    uint8_t data;

    // 复位
    data = 0x80;
    HAL_I2C_Mem_Write(&hi2c2, 0xD0, 0x6B, 1, &data, 1, 100);
    HAL_Delay(100);

    // 唤醒 + 选择陀螺X轴时钟（比内部振荡器精度高）
    data = 0x01;
    HAL_I2C_Mem_Write(&hi2c2, 0xD0, 0x6B, 1, &data, 1, 100);

    // 陀螺低通滤波器 DLPF = 42Hz (0x03)
    data = 0x03;
    HAL_I2C_Mem_Write(&hi2c2, 0xD0, 0x1A, 1, &data, 1, 100);

    // 采样率分频 SMPLRT_DIV = 9 → 1kHz / (1+9) = 100Hz 输出
    data = 0x09;
    HAL_I2C_Mem_Write(&hi2c2, 0xD0, 0x19, 1, &data, 1, 100);

    // 陀螺量程 ±500°/s
    data = 0x08;
    HAL_I2C_Mem_Write(&hi2c2, 0xD0, 0x1B, 1, &data, 1, 100);

    // 加速度量程 ±2g
    data = 0x00;
    HAL_I2C_Mem_Write(&hi2c2, 0xD0, 0x1C, 1, &data, 1, 100);

    // 加速度滤波器 44Hz (可选项)
    data = 0x03;
    HAL_I2C_Mem_Write(&hi2c2, 0xD0, 0x1D, 1, &data, 1, 100);


//     // 检测 MPU6050 是否应答
// if (HAL_I2C_IsDeviceReady(&hi2c2, 0xD0, 3, 100) == HAL_OK) {
//     printf("MPU6050 found at 0xD0\r\n");
// } else if (HAL_I2C_IsDeviceReady(&hi2c2, 0xD2, 3, 100) == HAL_OK) {
//     printf("MPU6050 found at 0xD2\r\n");
// } else {
//     printf("MPU6050 not found on hi2c2!\r\n");
// }
}


//MPU6050校准函数
void MPU6050_Calibrate(void)
{
    int16_t ax_raw=0;
    int16_t ay_raw=0;
    int16_t az_raw=0;

    int16_t gx_raw=0;
    int16_t gy_raw=0;
    int16_t gz_raw=0;

       // 校准参数初始化
    accel_x_offset = 0.0f;
    accel_y_offset = 0.0f;
    accel_z_offset = 0.0f;
    gyro_x_offset = 0.0f;
    gyro_y_offset = 0.0f;
    gyro_z_offset = 0.0f;

    for(uint16_t i=0;i<200;i++){
        HAL_I2C_Mem_Read(&hi2c2, 0xD1,preg1_Data,I2C_MEMADD_SIZE_8BIT,MPU_Data,14,50);
        ax_raw=(int16_t)((MPU_Data[0] << 8) | MPU_Data[1]);
        ay_raw=(int16_t)((MPU_Data[2] << 8) | MPU_Data[3]);
        az_raw=(int16_t)((MPU_Data[4] << 8) | MPU_Data[5]);

        gx_raw=(int16_t)((MPU_Data[8] << 8) | MPU_Data[9]);
        gy_raw=(int16_t)((MPU_Data[10] << 8) | MPU_Data[11]);
        gz_raw=(int16_t)((MPU_Data[12] << 8) | MPU_Data[13]);
        accel_x_raw_offset+=ax_raw;
        accel_y_raw_offset+=ay_raw;
        accel_z_raw_offset+=az_raw;
        gyro_x_raw_offset+=gx_raw;
        gyro_y_raw_offset+=gy_raw;
        gyro_z_raw_offset+=gz_raw;

        HAL_Delay(5);
    }
        // 计算校准偏移量
        accel_x_offset = (float)accel_x_raw_offset / 200.0f/16384.0f;
        accel_y_offset = (float)accel_y_raw_offset / 200.0f/16384.0f;
        accel_z_offset = (float)accel_z_raw_offset / 200.0f/16384.0f-1.0f;

        gyro_x_offset = (float)gyro_x_raw_offset / 200.0f/65.5f;
        gyro_y_offset = (float)gyro_y_raw_offset / 200.0f/65.5f;
        gyro_z_offset =( (float)gyro_z_raw_offset / 200.0f/65.5f);    
        
        HAL_Delay(5);
}

//MPU6050初始数据处理函数
void MPU6050_process(void)
{

    HAL_I2C_Mem_Read(&hi2c2, 0xD1,preg1_Data,I2C_MEMADD_SIZE_8BIT,MPU_Data,14,50);
      //ShowHex(MPU_Data,14);
    accel_raw_x = (int16_t)((MPU_Data[0] << 8) | MPU_Data[1]);
    accel_raw_y = (int16_t)((MPU_Data[2] << 8) | MPU_Data[3]);
    accel_raw_z = (int16_t)((MPU_Data[4] << 8) | MPU_Data[5]);

    temp_raw    = (uint16_t)((MPU_Data[6] << 8) | MPU_Data[7]);

    gyro_raw_x  = (int16_t)((MPU_Data[8] << 8) | MPU_Data[9]);
    gyro_raw_y  = (int16_t)((MPU_Data[10] << 8) | MPU_Data[11]);
    gyro_raw_z  = (int16_t)((MPU_Data[12] << 8) | MPU_Data[13]);    

      // 转换为物理量
    accel_x = accel_raw_x / 16384.0f;
    accel_y = accel_raw_y / 16384.0f;
    accel_z = accel_raw_z / 16384.0f;

    temperature = 36.53f + temp_raw / 340.0f;

    gyro_x = gyro_raw_x / 65.5f;
    gyro_y = gyro_raw_y / 65.5f;
    gyro_z = gyro_raw_z / 65.5f;

    // 校准
    accel_x -= accel_x_offset;
    accel_y -= accel_y_offset;
    accel_z -= accel_z_offset;

    gyro_x -= gyro_x_offset;
    gyro_y -= gyro_y_offset;
    gyro_z -= gyro_z_offset;
}

//MPU6050初始数据OLED显示函数
void MPU6050_OLED_Show(float ax, float ay, float az, float gx, float gy, float gz)
{
    char buff[16];
    OLED_NewFrame();

    OLED_PrintASCIIString(0, 0, "ax:", &afont8x6, OLED_COLOR_NORMAL);
    sprintf(buff, "%.2f", ax);
    OLED_PrintASCIIString(20, 0, buff, &afont8x6, OLED_COLOR_NORMAL);

    OLED_PrintASCIIString(0, 12, "ay:", &afont8x6, OLED_COLOR_NORMAL);
    sprintf(buff, "%.2f", ay);
    OLED_PrintASCIIString(20, 12, buff, &afont8x6, OLED_COLOR_NORMAL);

    OLED_PrintASCIIString(0, 24, "az:", &afont8x6, OLED_COLOR_NORMAL);
    sprintf(buff, "%.2f", az);
    OLED_PrintASCIIString(20, 24, buff, &afont8x6, OLED_COLOR_NORMAL);

    OLED_PrintASCIIString(64, 0, "gx:", &afont8x6, OLED_COLOR_NORMAL);
    sprintf(buff, "%.2f", gx);
    OLED_PrintASCIIString(84, 0, buff, &afont8x6, OLED_COLOR_NORMAL);

    OLED_PrintASCIIString(64, 12, "gy:", &afont8x6, OLED_COLOR_NORMAL);
    sprintf(buff, "%.2f", gy);
    OLED_PrintASCIIString(84, 12, buff, &afont8x6, OLED_COLOR_NORMAL);   

    OLED_PrintASCIIString(64, 24, "gz:", &afont8x6, OLED_COLOR_NORMAL);
    sprintf(buff, "%.2f", gz);
    OLED_PrintASCIIString(84, 24, buff, &afont8x6, OLED_COLOR_NORMAL);   

    OLED_ShowFrame();
}

//MPU6050姿态计算函数
void MPU6050_Cal_pose(float *roll,float *pitch)
{
    if (fabsf(accel_y) < 0.01f && fabsf(accel_z) < 0.01f) return;
    //获取静态倾角
    float accel_x_roll=atan2f(accel_y,accel_z)*57.29578f;
    float accel_y_pitch=atan2f(accel_x,sqrtf(accel_y*accel_y+accel_z*accel_z))*57.29578f;

    //互补滤波
    static float x_roll=0.0f;
    static float y_pitch=0.0f;
    float new_x_roll=x_roll+gyro_x*dt;
    float new_y_pitch=y_pitch+gyro_y*dt;

    x_roll=GYRO_TRUST*new_x_roll+ACCEL_TRUST*accel_x_roll;
    y_pitch=GYRO_TRUST*new_y_pitch+ACCEL_TRUST*accel_y_pitch;
    
    *roll=x_roll;
    *pitch=y_pitch;
}

