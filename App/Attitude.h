#ifndef __ATTITUDE_H
#define __ATTITUDE_H
#include <stdint.h>
typedef struct
{
    float acc_angle_raw;   // 加速度计原始角度
    float lowpass_accangle;       // 低通滤波角度
    float gyro_angle;      // 陀螺仪积分角度
    float highpass_gyroangle;  // 高通滤波陀螺仪积分角度
    float fusion_angle;    // 融合角度

    float dt;              // 解算周期
    float alpha;           // 滤波系数

    uint8_t initialized;   // 初始化标志
} Attitude_t;

void Attitude_Init(Attitude_t *att,float dt,float alpha);
void Attitude_Update(Attitude_t *att,float ay,float az,float gx);
#endif