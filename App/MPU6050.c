#include "stm32f1xx_hal.h"
#include "MyI2C.h"
#include "MPU6050.h"
#include <stdint.h>
#include <sys/types.h>

MPU_STATUS MPU6050_RedaReg(uint8_t reg,uint8_t *receiveByte)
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

    *receiveByte = I2C_ReadByte();
    I2C_SendAck(1);      /*漏掉了这两步*/
    I2C_Stop();
    
    return MPU_OK;
}

MPU_STATUS MPU6050_WriteReg(uint8_t reg,uint8_t sendByte)
{
    uint8_t ackbit;
    I2C_Start();
    I2C_SendByte(0XD0);
    ackbit = I2C_ReadAck();
    if (ackbit != 0) {
        return MPU_SLAVE_ADDR_NACK;
    }

    I2C_SendByte(reg);
    ackbit = I2C_ReadAck();
    if (ackbit != 0) {
        return MPU_REG_ADDR_NACK;
    }

    I2C_SendByte(sendByte);
    ackbit = I2C_ReadAck();
    if (ackbit != 0) {
        return MPU_WRITE_REG_NACK;
    }

    I2C_Stop();
    return MPU_OK;
}


MPU_STATUS MPU6050_ReadAxyz(uint8_t *XH_Data,uint8_t *XL_Data,uint8_t *YH_Data,uint8_t *YL_Data,uint8_t *ZH_Data,uint8_t *ZL_Data)
{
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

    *XH_Data = I2C_ReadByte();
    I2C_SendAck(0);     
    *XL_Data = I2C_ReadByte();
    I2C_SendAck(0);
    *YH_Data = I2C_ReadByte();
    I2C_SendAck(0);     
    *YL_Data = I2C_ReadByte(); 
    I2C_SendAck(0);    
    *ZH_Data = I2C_ReadByte();
    I2C_SendAck(0);
    *ZL_Data = I2C_ReadByte();
    I2C_SendAck(1);
    I2C_Stop();
    
    return MPU_OK;
}