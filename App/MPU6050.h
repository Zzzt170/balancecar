#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

typedef enum{
    MPU_SLAVE_ADDR_NACK = 0,
    MPU_REG_ADDR_NACK,
    MPU_READ_REG_NACK,
    MPU_WRITE_REG_NACK,
    MPU_OK
}MPU_STATUS;

typedef enum{
    Range_2g = 0x00,
    Range_4g = 0x08,
    Range_8g = 0x10,
    Range_16g = 0x18
}MPU_AccelFullScaleRange;

typedef enum{
    Range_250 = 0x00,
    Range_500 = 0x08,
    Range_1000 = 0x10,
    Range_2000 = 0x18
}MPU_GyroFullScaleRange;

typedef struct      //a = Accelerometer（加速度计） g = Gyroscope（陀螺仪）
{
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
}MPU6050_RawData;

typedef struct
{
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
}MPU6050_PhysicalData;

MPU_STATUS MPU6050_RedaReg(uint8_t reg,uint8_t *buf,uint8_t len);
MPU_STATUS MPU6050_WriteReg(uint8_t reg,uint8_t sendByte);
int16_t MPU6050_ConvertToInt16(uint8_t buf1,uint8_t buf2);
MPU_STATUS MPU6050_ReadRawData(MPU6050_RawData *rawdata);
void MPU6050_ConvertRawToPhysicalUnits(MPU6050_RawData rawdata,MPU6050_PhysicalData *PhysicalUnits);
MPU_STATUS MPU6050_SetAccelRange(MPU_AccelFullScaleRange range);
MPU_STATUS MPU6050_SetGyroRange(MPU_GyroFullScaleRange range);
void MPU6050_GyroZeroBias(MPU6050_PhysicalData PhysicalData,float *bias_gx,float *bias_gy,float *bias_gz);

#endif
