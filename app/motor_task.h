#ifndef M3508_SOCKETCAN_MOTOR_TASK_H
#define M3508_SOCKETCAN_MOTOR_TASK_H

#include <signal.h>

/* 对应 STM32 的 motor_task()：运行 100 Hz 速度闭环直到 *keep_running 变为 0 */
void motor_task_run(const char *ifname, float target_rpm,
                    const volatile sig_atomic_t *keep_running);

#endif // M3508_SOCKETCAN_MOTOR_TASK_H
