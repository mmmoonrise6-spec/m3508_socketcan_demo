#define _DEFAULT_SOURCE

#include "app_can.h"

#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <time.h>

static atomic_bool keep_running = true;

static void handle_sigint(int sig)
{
    (void)sig;
    atomic_store(&keep_running, false);
}

static void sleep_ms(long ms)
{
    struct timespec req;
    req.tv_sec = ms / 1000;
    req.tv_nsec = (ms % 1000) * 1000000L;
    nanosleep(&req, NULL);
}

int main(int argc, char *argv[])
{
    const char *ifname = (argc > 1) ? argv[1] : "vcan0";
    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);

    if (app_can_init(ifname) != 0)
    {
        return 1;
    }

    printf("[Step2] 已启动后台接收线程（接口：%s，超时阈值：50 ms）\n", ifname);
    printf("        主循环每 10 ms 非阻塞轮询一次反馈状态，按 Ctrl+C 退出。\n");

    bool last_ok = false;
    int print_div = 0;

    while (atomic_load(&keep_running))
    {
        motor_measure_t fb = {0};
        const bool ok = motor_3508_get_feedback(&fb);

        if (ok)
        {
            if (!last_ok)
            {
                printf("[Step2] >>> 电机上线！\n");
                print_div = 0;
            }
            /* 在线时每 50 ms 打印一次，避免刷屏 */
            if (++print_div >= 5)
            {
                print_div = 0;
                printf("[Step2][在线] angle=%4u  speed=%5d rpm  current=%5d  temp=%2d C\n",
                       fb.angle_ecd, fb.speed_rpm, fb.current_raw, fb.temperate);
                fflush(stdout);
            }
        }
        else
        {
            if (last_ok)
            {
                printf("[Step2] <<< 电机掉线！（超过 50 ms 未收到 0x201）\n");
                fflush(stdout);
                print_div = 0;
            }
            else if (++print_div >= 20) /* 离线时每 200 ms 提示一次 */
            {
                print_div = 0;
                printf("[Step2][离线] 主循环仍在正常运行，等待 0x201...\n");
                fflush(stdout);
            }
        }

        last_ok = ok;
        sleep_ms(10); /* 模拟 100 Hz 控制周期（对应 STM32 的 osDelay(10)） */
    }

    printf("\n[Step2] 正在停止接收线程并关闭 CAN...\n");
    app_can_close();
    printf("[Step2] 已干净退出。\n");
    return 0;
}
