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
MPU_STATUS MPU6050_RedaAz(uint8_t *H_Data,uint8_t *L_Data);

#endif
