#include "pid.h"

#include <stddef.h>

/* 这份 PID 实现直接复用自你的 STM32 工程，核心算法一行未改！ */
motor_t motor_3508;

static float clamp_symmetric(float value, float limit)
{
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

void PID_init(pid_type_def *pid, const float PID[3], float max_out, float max_iout)
{
    if (pid == NULL || PID == NULL)
    {
        return;
    }

    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    pid->error[0] = pid->error[1] = pid->error[2] = pid->Pout = pid->Iout = pid->Dout = pid->out = 0.0f;
}

float PID_calc(pid_type_def *pid, float ref, float set)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->error[0] = set - ref;
    pid->set = set;
    pid->fdb = ref;

    /* Kp */
    pid->Pout = pid->Kp * pid->error[0];

    /* Ki */
    pid->Iout = clamp_symmetric(pid->Iout + pid->Ki * pid->error[0], pid->max_iout);

    /* Kd */
    pid->Dout = pid->Kd * (pid->error[0] - pid->error[1]);

    pid->out = clamp_symmetric(pid->Pout + pid->Iout + pid->Dout, pid->max_out);

    return pid->out;
}
