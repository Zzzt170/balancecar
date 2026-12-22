#include "stm32f1xx_hal.h"
#include "MyI2C.h"
#include "stm32f1xx_hal_def.h"
#include "MPU6050.h"
#include <stdint.h>
#include <sys/types.h>

/*默认量程换算单位*/
static float accel_lsb_per_g = 16384.0f; /* ±2g */
static float gyro_lsb_per_dps = 131.0f;  /* ±250°/s */

/*陀螺仪零偏值*/
static float gyro_bias_gx = 0.0f;
static float gyro_bias_gy = 0.0f;
static float gyro_bias_gz = 0.0f;

/*陀螺仪残余零偏计算*/
static float sum_gx = 0.0f;       // 角速度累加值
static uint32_t sample_count = 0; // 有效采样次数
static uint8_t group_count = 0;   // 已完成测量组数
/* 残余零偏测量完成标志，中断里置位，主循环里查询 */
static volatile uint8_t residual_bias_done = 0;

/*进一步优化了该函数，可以实现通用的寄存器读取，传入数组的首地址*/
/*uint8_t *buf 对编译器来说只是一个地址，它并不知道这个地址指向的是一个数组的首元素，还是一个单独的变量。你传入 &receiveByte 和传入 buf[14] 的数组名，在函数里完全一样
如果len等于1，函数里 buf[0] 就是 receiveByte，等价于 receiveByte = I2C_ReadByte();*/
MPU_STATUS MPU6050_ReadReg(uint8_t reg,uint8_t *buf,uint8_t len)
{
    uint8_t ackbit;
    I2C_Start();
    I2C_SendByte(0XD0);
    ackbit = I2C_ReadAck();
    if (ackbit != 0)         /*起初是判断它是不是等于1，但我没有给ackbit赋初值，可能是任意值，所以还不如判断它如果不是0*/
    {
        I2C_Stop();
        return MPU_SLAVE_ADDR_NACK;
    }

    I2C_SendByte(reg);
    ackbit = I2C_ReadAck();
    if (ackbit != 0)                  /*起始这里是可以直接简化为 if(I2C_ReadAck() != 0)的*/
    {
        I2C_Stop();
        return MPU_REG_ADDR_NACK;
    }

    I2C_Start();
    I2C_SendByte(0XD1);
    ackbit = I2C_ReadAck();
    if (ackbit != 0) 
    {
        I2C_Stop();
       return MPU_READ_REG_NACK;
    }   

    for (int i = 0; i < len; i ++) 
    {
        buf[i] = I2C_ReadByte();
        I2C_SendAck(i == len - 1);
    }

    I2C_Stop();
    return MPU_OK;
}

/*写寄存器*/
MPU_STATUS MPU6050_WriteReg(uint8_t reg,uint8_t sendByte)
{
    uint8_t ackbit;
    I2C_Start();
    I2C_SendByte(0XD0);
    ackbit = I2C_ReadAck();
    if (ackbit != 0) {
        I2C_Stop();
        return MPU_SLAVE_ADDR_NACK;
    }

    I2C_SendByte(reg);
    ackbit = I2C_ReadAck();
    if (ackbit != 0) {
        I2C_Stop();
        return MPU_REG_ADDR_NACK;
    }

    I2C_SendByte(sendByte);
    ackbit = I2C_ReadAck();
    if (ackbit != 0) {
        I2C_Stop();
        return MPU_WRITE_REG_NACK;
    }

    I2C_Stop();
    return MPU_OK;
}

/*将读取到的高8位和低8位数据合成16位有符号数*/
int16_t MPU6050_ConvertToInt16(uint8_t buf1,uint8_t buf2)
{
    return (int16_t)(((int16_t)buf1 << 8) | buf2);
}

MPU_STATUS MPU6050_ReadRawData(MPU6050_RawData *rawdata)
{
    /*加速度计寄存器和温度寄存器以及陀螺仪寄存器 三者的地址是连续的*/
    /*为了使数据的实时性，需要在调用一次函数里读取完这一时刻的加速度和陀螺仪*/
    /*ai:MPU6050 内部有数据寄存器更新机制，连续读取可以保证这一组传感器数据来自同一个采样时刻,保证时间的一致性*/
#if 0
    uint8_t buf[14];
    uint8_t ackbit;
    I2C_Start();
    I2C_SendByte(0XD0);   //从机地址写
    ackbit = I2C_ReadAck();
    if (ackbit != 0)         
    {
        I2C_Stop();
        return MPU_SLAVE_ADDR_NACK;
    }

    I2C_SendByte(0x3B);     //寄存器地址
    ackbit = I2C_ReadAck();
    if (ackbit != 0)                  
    {
        I2C_Stop();
        return MPU_REG_ADDR_NACK;
    }

    I2C_Start();
    I2C_SendByte(0XD1);     //从机地址读
    ackbit = I2C_ReadAck();
    if (ackbit != 0) 
    {
        I2C_Stop();
       return MPU_READ_REG_NACK;
    }   

    for (int i = 0; i < 14; i ++)   //读取
    {
        buf[i] = I2C_ReadByte();
        /*其实可以直接一段话 I2C_SendAck(i == 13);  当i = 13 返回值是1，当i不等于13的时候 返回值就为0*/
        if (i != 13) 
        {
            I2C_SendAck(0);  
        }
        else {
            I2C_SendAck(1);
        }
    }

    I2C_Stop();   
#else             /*写了通用的读寄存器函数 就可以直接复用他*/
    uint8_t buf[14];        
    MPU_STATUS  statu;
    statu = MPU6050_ReadReg(0X3b, buf, 14);
    if (statu != MPU_OK) {
        return statu;
    }    
#endif
    rawdata->ax= MPU6050_ConvertToInt16(buf[0],buf[1]);
    rawdata->ay= MPU6050_ConvertToInt16(buf[2],buf[3]);
    rawdata->az= MPU6050_ConvertToInt16(buf[4],buf[5]);
    rawdata->gx= MPU6050_ConvertToInt16(buf[8],buf[9]);
    rawdata->gy= MPU6050_ConvertToInt16(buf[10],buf[11]);
    rawdata->gz= MPU6050_ConvertToInt16(buf[12],buf[13]);
    
    return MPU_OK;
}

/*将原始数值转换成有单位的物理量*/
void MPU6050_ConvertRawToPhysicalUnits(MPU6050_RawData rawdata,MPU6050_PhysicalData *PhysicalUnits)
{
    PhysicalUnits->ax = rawdata.ax / accel_lsb_per_g;
    PhysicalUnits->ay = rawdata.ay / accel_lsb_per_g;
    PhysicalUnits->az = rawdata.az / accel_lsb_per_g;

    PhysicalUnits->gx = rawdata.gx / gyro_lsb_per_dps;
    PhysicalUnits->gy = rawdata.gy / gyro_lsb_per_dps;
    PhysicalUnits->gz = rawdata.gz / gyro_lsb_per_dps;
}

/*设置量程*/
MPU_STATUS MPU6050_SetAccelRange(MPU_AccelFullScaleRange range)
{
    MPU_STATUS statu;
    statu = MPU6050_WriteReg(0x1C, (uint8_t)range);
    if (statu != MPU_OK) {
        return statu;
    }

    switch (range)
    {
        case Range_2g:
            accel_lsb_per_g = 16384.0f;
            break;

        case Range_4g:
            accel_lsb_per_g = 8192.0f;
            break;

        case Range_8g:
            accel_lsb_per_g = 4096.0f;
            break;

        case Range_16g:
            accel_lsb_per_g = 2048.0f;
            break;
    }

    return statu;
}

/*设置陀螺仪量程*/
MPU_STATUS MPU6050_SetGyroRange(MPU_GyroFullScaleRange range)
{
    MPU_STATUS statu;
    statu = MPU6050_WriteReg(0x1B, (uint8_t)range);
    if (statu != MPU_OK) {
        return statu;
    }

    switch (range)
    {
        case Range_250:
            gyro_lsb_per_dps = 131.0f;
            break;

        case Range_500:
            gyro_lsb_per_dps = 65.5f;
            break;

        case Range_1000:
            gyro_lsb_per_dps = 32.8f;
            break;

        case Range_2000:
            gyro_lsb_per_dps = 16.4f;
            break;
    }

    return statu;
}

/*计算陀螺仪零偏 用gettick函数测量过时间 用时2301ms*/
MPU_STATUS MPU6050_GyroZeroBias()
{
    MPU_STATUS statu;
    MPU6050_RawData rawdata;
    MPU6050_PhysicalData PhysicalData;
    float sum_gx = 0.0f;
    float sum_gy = 0.0f;
    float sum_gz = 0.0f;
    uint16_t count = 0;
    HAL_Delay(500);   //等待mpu6050上电稳定

    while(count < 300) 
    {
        statu = MPU6050_ReadRawData(&rawdata);
        if (statu == MPU_OK) 
        {
            MPU6050_ConvertRawToPhysicalUnits(rawdata, &PhysicalData);
            sum_gx += PhysicalData.gx;
            sum_gy += PhysicalData.gy;
            sum_gz += PhysicalData.gz;
            count ++;
        }
        else 
        {
            return statu;
        }
        HAL_Delay(5);
    }

    gyro_bias_gx = sum_gx / count;
    gyro_bias_gy= sum_gy / count;
    gyro_bias_gz = sum_gz / count;

    return MPU_OK;
}

/*校准陀螺仪零偏*/
void MPU6050_CompensateGyro(MPU6050_PhysicalData *PhysicalData)
{
    PhysicalData->gx -= gyro_bias_gx;
    PhysicalData->gy -= gyro_bias_gy;
    PhysicalData->gz -= gyro_bias_gz;
}

/*读取陀螺仪零偏值(只读接口，static变量仍然只在MPU6050.c内部有效)*/
void MPU6050_GetGyroBias(MPU6050_GyroBias *bias)
{
    bias->gx = gyro_bias_gx;
    bias->gy = gyro_bias_gy;
    bias->gz = gyro_bias_gz;
}

/*开启DLPF低通滤波器*/
MPU_STATUS MPU6050_SetDLPF(DLPF_Bandwidth Bandwidth)
{
    MPU_STATUS statu;
    uint8_t receiveByte;
    statu = MPU6050_WriteReg(0x1A, (uint8_t)Bandwidth);
    if (statu != MPU_OK) 
    {
        return statu;
    }

    statu = MPU6050_ReadReg(0x1A, &receiveByte, 1);
    if (statu != MPU_OK) 
    {
        return statu;
    }
    if ((receiveByte & 0x07) != (uint8_t)Bandwidth)   /*0x1A 的 DLPF_CFG 在 bit[2:0]，掩码是 0x07 不是 0x04*/
    {
        statu = MPR_WRITE_REG_ERROR;
    }
    return statu;
}

/*计算残余零偏*/
void MPU6050_MeasureResidualBias(float gx,float *residual_bias)
{
    if (sample_count < 6000 && group_count < 10) 
    {
        sum_gx += gx;
        sample_count++;
    }
    if (sample_count == 6000)
    {
        residual_bias[group_count] = sum_gx / 6000.0f;
        group_count++;
        sample_count =0;
        sum_gx = 0;   
        
        if (group_count >= 10)
        {
            residual_bias_done = 1;
        }
    }
}

uint8_t MPU6050_IsResidualBiasDone(void)
{
    return residual_bias_done;
}

MPU_STATUS MPU6050_Init(void)
{
    MPU_STATUS status;
    uint8_t receiveByte;

    /* 读取设备身份 */
    status = MPU6050_ReadReg(0x75, &receiveByte, 1);
    if (status != MPU_OK)
    {
        return status;
    }

    /* 检查设备身份 */
    if (receiveByte != 0x68)
    {
        return MPU_WHO_AM_I_ERROR;
    }

    /* 解除睡眠模式 */
    status = MPU6050_WriteReg(0x6B, 0x01);
    if (status != MPU_OK)
    {
        return status;
    }

    /* 设置加速度计量程 */
    status = MPU6050_SetAccelRange(Range_2g);
    if (status != MPU_OK)
    {
        return status;
    }

    /* 设置陀螺仪量程 */
    status = MPU6050_SetGyroRange(Range_500);
    if (status != MPU_OK)
    {
        return status;
    }

    /* 设置数字低通滤波器 */
    status = MPU6050_SetDLPF(Bandwidth_42);
    if (status != MPU_OK)
    {
        return status;
    }

    /* 计算陀螺仪零偏 */
    return MPU6050_GyroZeroBias();
}

MPU_STATUS MPU6050_GetData(MPU6050_PhysicalData *PhysicalData)
{
    MPU_STATUS status;
    MPU6050_RawData rawdata;

    /* 检查指针 */
    if (PhysicalData == NULL)
    {
        return MPU_INVALID_PARAM;
    }

    /* 读取原始数据 */
    status = MPU6050_ReadRawData(&rawdata);

    if (status != MPU_OK)
    {
        return status;
    }

    /* 转换物理量 */
    MPU6050_ConvertRawToPhysicalUnits(rawdata, PhysicalData);

    /* 补偿陀螺仪零偏 */
    MPU6050_CompensateGyro(PhysicalData);

    return MPU_OK;
}