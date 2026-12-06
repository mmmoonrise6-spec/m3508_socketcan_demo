#ifndef M3508_SOCKETCAN_PID_H
#define M3508_SOCKETCAN_PID_H

#include "app_can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define M3508_MOTOR_POSITION_PID_KP       0.3f
#define M3508_MOTOR_POSITION_PID_KI       0.0f
#define M3508_MOTOR_POSITION_PID_KD       0.0f
#define M3508_MOTOR_POSITION_PID_MAX_OUT  1000.0f
#define M3508_MOTOR_POSITION_PID_MAX_IOUT 2000.0f

typedef struct
{
    /* PID 三参数 */
    float Kp;
    float Ki;
    float Kd;

    float max_out;  /* 最大输出 */
    float max_iout; /* 最大积分输出 */

    float set;
    float fdb;

    float out;
    float Pout;
    float Iout;
    float Dout;

    float error[3]; /* 误差项：0 最新，1 上一次 */
} pid_type_def;

/* 电机数据（与原 STM32 工程完全一致） */
typedef struct
{
    const volatile motor_measure_t *chassis_motor_measure;
    pid_type_def motor_pid[2]; /* [0]--Speed_Pid [1]--Position_Pid */
    float position;
    float position_set;
    float speed;
    float speed_set;
    float give_current;
} motor_t;

extern motor_t motor_3508;

void PID_init(pid_type_def *pid, const float PID[3], float max_out, float max_iout);
float PID_calc(pid_type_def *pid, float ref, float set);

#ifdef __cplusplus
}
#endif

#endif // M3508_SOCKETCAN_PID_H
