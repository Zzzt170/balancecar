#ifndef __MY_I2C_H
#define __MY_I2C_H

void I2C_Start();
void I2C_Stop();
void I2C_SendByte(uint8_t SendByte);
uint8_t I2C_ReadByte();
void I2C_SendAck(uint8_t AckBit);
uint8_t I2C_ReadAck();

#endif
