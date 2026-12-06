#include "motor_task.h"

#include "app_can.h"
#include "pid.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

#define CONTROL_PERIOD_MS 10L

/* 与你原 STM32 工程 motor_task.c 完全一致的 PID 参数 */
static const float speed_gains[3] = {4.0f, 0.2f, 0.0f}; /* Kp, Ki, Kd */
static const float speed_max_out = 1000.0f;             /* 电流指令限幅 */
static const float speed_max_iout = 300.0f;             /* 积分项限幅 */

/* 把时间点往前推进 period_ms 毫秒 */
static void timespec_add_ms(struct timespec *ts, long period_ms)
{
    ts->tv_sec += period_ms / 1000L;
    ts->tv_nsec += (period_ms % 1000L) * 1000000L;
    if (ts->tv_nsec >= 1000000000L)
    {
        ts->tv_sec += 1;
        ts->tv_nsec -= 1000000000L;
    }
}

/* 绝对时间定时休眠：等价于 FreeRTOS 的 osDelayUntil()，避免固定周期累积漂移 */
static void sleep_until_next_tick(struct timespec *next_tick, long period_ms)
{
    timespec_add_ms(next_tick, period_ms);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next_tick, NULL) == EINTR)
    {
        /* 若被信号打断直接返回，交给外层 while (*keep_running) 判断是否退出 */
        break;
    }
}

void motor_task_run(const char *ifname, float target_rpm,
                    const volatile sig_atomic_t *keep_running)
{
    pid_type_def *speed_pid = &motor_3508.motor_pid[0];
    motor_measure_t feedback = {0};
    bool had_feedback = false;
    uint8_t print_count = 0;

    PID_init(speed_pid, speed_gains, speed_max_out, speed_max_iout);
    if (app_can_init(ifname) != 0)
    {
        fprintf(stderr, "[Controller] 初始化 SocketCAN (%s) 失败。\n", ifname);
        return;
    }

    printf("[Controller] 已启动 100 Hz 速度闭环（接口：%s，目标转速：%.1f rpm，Kp=%.2f, Ki=%.2f, Kd=%.2f）\n",
           ifname, target_rpm, speed_gains[0], speed_gains[1], speed_gains[2]);
    printf("             按 Ctrl+C 安全停机（退出前会自动下发 0 电流）。\n");
    fflush(stdout);

    struct timespec next_tick;
    clock_gettime(CLOCK_MONOTONIC, &next_tick);

    while (*keep_running)
    {
        const bool feedback_ok = motor_3508_get_feedback(&feedback);
        motor_3508.speed_set = target_rpm;
        motor_3508.give_current = 0.0f;

        if (feedback_ok)
        {
            motor_3508.speed = (float)feedback.speed_rpm;
            motor_3508.give_current = PID_calc(speed_pid,
                                               motor_3508.speed,
                                               motor_3508.speed_set);
        }
        else if (had_feedback)
        {
            /* 反馈丢失，清空旧的积分和误差历史（与原 STM32 代码完全一致） */
            PID_init(speed_pid, speed_gains, speed_max_out, speed_max_iout);
        }
        had_feedback = feedback_ok;

        (void)cmd_motor(0x200, (int16_t)motor_3508.give_current, 0, 0, 0);

        /* 每 5 个周期（50 ms）打印一次状态，对应原 STM32 的 plot4() */
        if (++print_count >= 5)
        {
            print_count = 0;
            printf("[Controller][%s] set=%6.1f rpm | speed=%6.1f rpm | cur_fdb=%5d | cur_cmd=%6.1f\n",
                   feedback_ok ? "在线" : "离线",
                   motor_3508.speed_set,
                   feedback_ok ? motor_3508.speed : 0.0f,
                   feedback_ok ? feedback.current_raw : 0,
                   motor_3508.give_current);
            fflush(stdout);
        }

        sleep_until_next_tick(&next_tick, CONTROL_PERIOD_MS);
    }

    /* 实机安全习惯：程序退出前显式发一帧 0 电流，防止真电机继续带电滑行 */
    printf("\n[Controller] 收到退出信号，下发 0 电流并关闭 CAN...\n");
    (void)cmd_motor(0x200, 0, 0, 0, 0);
    app_can_close();
    printf("[Controller] 已安全退出。\n");
}
