#include "Attitude.h"
#include "math.h"

/*初始化函数主要完成清楚历史数据，保证算法从一个确定的状态开始工作，配置算法参数以及设置首次采样标志*/
void Attitude_Init(Attitude_t *att,float dt,float alpha)
{
    att->acc_angle_raw = 0.0f;
    att->lowpass_accangle = 0.0f;
    att->gyro_angle = 0.0f;
    att->highpass_gyroangle = 0.0f;
    att->fusion_angle = 0.0f;
    att->initialized = 0;

    att->dt = dt;
    att->alpha = alpha;
}

void Attitude_Update(Attitude_t *att,float ay,float az,float gx)
{
    att->acc_angle_raw = atan2f(-ay,az) * 180.0f / 3.1415926f;
    if (att->initialized == 0)
    {
        /*初始化滤波角度*/
        att->lowpass_accangle = att->acc_angle_raw;
        att->fusion_angle = att->acc_angle_raw;;
        att->initialized = 1;
        return ;
    }
    else
    {
        /*加速度计一阶低通滤波*/
        att->lowpass_accangle += (1.0f - att->alpha)*(att->acc_angle_raw- att->lowpass_accangle);

        /*陀螺仪独立积分角度*/
        att->gyro_angle += (-gx) * att->dt;

        /*互补滤波角度*/
        att->fusion_angle = att->alpha * (att->fusion_angle+ (-gx) * att->dt) + (1.0f - att->alpha)*att->acc_angle_raw;

        /*陀螺仪高通滤波*/
        att->highpass_gyroangle = att->fusion_angle - att->lowpass_accangle;
    }
}