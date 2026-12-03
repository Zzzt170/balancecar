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


MPU_STATUS MPU6050_RedaReg(uint8_t reg,uint8_t *receiveByte);
MPU_STATUS MPU6050_WriteReg(uint8_t reg,uint8_t sendByte);
MPU_STATUS MPU6050_ReadAxyz(uint8_t *XH_Data,uint8_t *XL_Data,uint8_t *YH_Data,uint8_t *YL_Data,uint8_t *ZH_Data,uint8_t *ZL_Data);

#endif
