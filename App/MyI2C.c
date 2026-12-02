#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_gpio.h"
#include <stdint.h>

/*自己犯了一些错误*/
/*起初写的时序，在读写结束后SCL都置于高电平，这会导致结束前SDA如果是高电平，拉低高电平就会产生起始条件了*/
/*在起始时序里，起初是先拉高SCL后拉高SDA，如果在重复起始里SDA之前是低的话，这样就会出现停止条件*/

/*总结： 起始的时候要避免出现停止的情况 停止的时候要避免出现起始的情况*/
/*每发完或读完一位，在函数交接前把 SCL 拉低。这样准备下一位、释放 SDA 或准备 STOP 时，都能在 SCL 低电平期间改变 SDA*/

/*在接受应答和接受字节数据之前,并没有释放SDA，这会导致读取的数据可能是之前主机自己放的*/
/*发送字节数据的时候，忽略了按位与发出去的并不是0或1，需要两次取反*/



#define MPU6050_SCL_PORT GPIOB
#define MPU6050_SDA_PORT GPIOB

#define MPU6050_SCL_PIN GPIO_PIN_8
#define MPU6050_SDA_PIN GPIO_PIN_9


void I2C_W_SCL(uint8_t BitValue)
{
    HAL_GPIO_WritePin(MPU6050_SCL_PORT, MPU6050_SCL_PIN, (GPIO_PinState)BitValue);
}

void I2C_W_SDA(uint8_t BitValue)
{
    HAL_GPIO_WritePin(MPU6050_SDA_PORT, MPU6050_SDA_PIN, (GPIO_PinState)BitValue);
}

uint8_t I2C_R_SDA()
{
    uint8_t BitValue;
    BitValue = HAL_GPIO_ReadPin(MPU6050_SDA_PORT,MPU6050_SDA_PIN);
    return BitValue; 
}

void I2C_Start()
{
    I2C_W_SDA(1);
    I2C_W_SCL(1);
    I2C_W_SDA(0);
    I2C_W_SCL(0);
}

void I2C_Stop()            /*需要确保在停止前SCL为低电平，如果为高电平，SDA也是高的话后续就会导致出现起始信号*/
{
    I2C_W_SDA(0);   
    I2C_W_SCL(1);
    I2C_W_SDA(1);
}

void I2C_SendByte(uint8_t SendByte)
{
    uint8_t i;
    for (i = 0; i < 8; i++) 
    {
        I2C_W_SDA(!!(SendByte & (0x80 >> i)));  /*两个!可以对数据进行两次逻辑取反，作用是把非0值统一转换为1，即：!!(0) = 0，!!(非0) = 1*/
        I2C_W_SCL(1);            
        I2C_W_SCL(0); 
    }
}

uint8_t I2C_ReadByte()
{
    uint8_t i;
    uint8_t ReadByte = 0x00;
    I2C_W_SDA(1);      /*之前自己疏忽的地方，读取之前要先释放SDA*/
    for (i = 0; i < 8; i++) 
    {
        I2C_W_SCL(1);
        if(I2C_R_SDA())
        {
            ReadByte |= (0x80 >> i);
        }
        I2C_W_SCL(0);
    }

    return ReadByte;
}

void I2C_SendAck(uint8_t AckBit)
{
    I2C_W_SDA(AckBit);
    I2C_W_SCL(1);       
    I2C_W_SCL(0); 
}

uint8_t I2C_ReadAck()
{
    uint8_t AckBit;
    I2C_W_SDA(1);        /*主机释放SDA*/
    I2C_W_SCL(1);
    AckBit = I2C_R_SDA();
    I2C_W_SCL(0);           /*自己漏了拉低SCL这一步*/
    if (AckBit == 1)
    {
        
    }

    return AckBit;
}

