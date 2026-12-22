#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

typedef enum{
    MPU_OK = 0,
    MPU_SLAVE_ADDR_NACK,
    MPU_REG_ADDR_NACK,
    MPU_READ_REG_NACK,
    MPU_WRITE_REG_NACK,
    MPR_WRITE_REG_ERROR,
    MPU_WHO_AM_I_ERROR,  //通信成功，但设备身份不符合预期
    MPU_INVALID_PARAM  //调用者传入了非法参数，例如空指针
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

typedef struct      /*陀螺仪零偏值*/
{
    float gx;
    float gy;
    float gz;
}MPU6050_GyroBias;

typedef enum
{
    Bandwidth_256 = 0x00,
    Bandwidth_188 = 0x01,
    Bandwidth_98 = 0x02,
    Bandwidth_42 = 0x03,
    Bandwidth_20 = 0x04,
    Bandwidth_10 = 0x05,
    Bandwidth_5 = 0x06
}DLPF_Bandwidth;

MPU_STATUS MPU6050_ReadReg(uint8_t reg,uint8_t *buf,uint8_t len);
MPU_STATUS MPU6050_WriteReg(uint8_t reg,uint8_t sendByte);
int16_t MPU6050_ConvertToInt16(uint8_t buf1,uint8_t buf2);
MPU_STATUS MPU6050_ReadRawData(MPU6050_RawData *rawdata);
void MPU6050_ConvertRawToPhysicalUnits(MPU6050_RawData rawdata,MPU6050_PhysicalData *PhysicalUnits);
MPU_STATUS MPU6050_SetAccelRange(MPU_AccelFullScaleRange range);
MPU_STATUS MPU6050_SetGyroRange(MPU_GyroFullScaleRange range);
MPU_STATUS MPU6050_GyroZeroBias();
void MPU6050_CompensateGyro(MPU6050_PhysicalData *PhysicalData);
void MPU6050_GetGyroBias(MPU6050_GyroBias *bias);
MPU_STATUS MPU6050_SetDLPF(DLPF_Bandwidth Bandwidth);
void MPU6050_MeasureResidualBias(float gx,float *residual_bias);
uint8_t MPU6050_IsResidualBiasDone(void);
MPU_STATUS MPU6050_Init(void);
MPU_STATUS MPU6050_GetData(MPU6050_PhysicalData *PhysicalData);
#endif
