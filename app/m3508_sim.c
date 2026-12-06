#include <errno.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define SIM_PERIOD_MS       1L      /* 1 kHz 物理仿真与反馈频率（和大疆 C620 一致） */
#define CMD_WATCHDOG_MS     100ULL  /* 超过 100 ms 没收到 0x200 指令时电调自动断流 */
#define CURRENT_RAW_LIMIT   16384   /* C620 协议最大电流原始值（对应 ±20 A） */

static volatile sig_atomic_t keep_running = 1;

static void handle_exit_signal(int sig)
{
    (void)sig;
    keep_running = 0;
}

static uint64_t now_monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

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

/* 打开并绑定 SocketCAN：注意这里的过滤器是 0x200（与控制器正好相反！） */
static int sim_can_open(const char *ifname)
{
    const int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0)
    {
        perror("socket(PF_CAN)");
        return -1;
    }

    struct ifreq ifr = {0};
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0)
    {
        perror("ioctl(SIOCGIFINDEX)");
        close(fd);
        return -1;
    }

    /* 虚拟电调只收控制器发来的 0x200 控制帧 */
    struct can_filter rfilter = {
        .can_id = 0x200U,
        .can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG,
    };
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter)) < 0)
    {
        perror("setsockopt(CAN_RAW_FILTER)");
        close(fd);
        return -1;
    }

    struct sockaddr_can addr = {
        .can_family = AF_CAN,
        .can_ifindex = ifr.ifr_ifindex,
    };
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
        perror("bind(AF_CAN)");
        close(fd);
        return -1;
    }

    return fd;
}

/* 按大疆 C620 协议打包并发送 0x201（1 号电机反馈帧） */
static int sim_send_feedback(int fd, uint16_t angle_ecd, int16_t speed_rpm,
                             int16_t current_raw, uint8_t temperature)
{
    struct can_frame frame = {0};
    frame.can_id = 0x201U;
    frame.can_dlc = 8;

    frame.data[0] = (uint8_t)(angle_ecd >> 8);
    frame.data[1] = (uint8_t)angle_ecd;
    frame.data[2] = (uint8_t)((uint16_t)speed_rpm >> 8);
    frame.data[3] = (uint8_t)speed_rpm;
    frame.data[4] = (uint8_t)((uint16_t)current_raw >> 8);
    frame.data[5] = (uint8_t)current_raw;
    frame.data[6] = temperature;
    frame.data[7] = 0;

    return (write(fd, &frame, sizeof(frame)) == (ssize_t)sizeof(frame)) ? 0 : -1;
}

static int16_t clamp_i16(int value, int limit)
{
    if (value > limit)
    {
        return (int16_t)limit;
    }
    if (value < -limit)
    {
        return (int16_t)-limit;
    }
    return (int16_t)value;
}

int main(int argc, char *argv[])
{
    const char *ifname = (argc > 1) ? argv[1] : "vcan0";
    signal(SIGINT, handle_exit_signal);
    signal(SIGTERM, handle_exit_signal);

    const int fd = sim_can_open(ifname);
    if (fd < 0)
    {
        return 1;
    }

    printf("[M3508_Sim] 虚拟 1 号 M3508 电机已上线（接口：%s，反馈频率：1 kHz）\n", ifname);
    printf("            监听 0x200 电流指令 -> 按动力学模型更新转速/角度 -> 发回 0x201\n");
    fflush(stdout);

    /* 简化的物理模型参数（一阶旋转动力学：d(rpm)/dt = K_accel * I - B * rpm） */
    const double dt = (double)SIM_PERIOD_MS / 1000.0;
    const double k_accel = 3.0; /* 电流转加速度系数 */
    const double damping = 1.5; /* 粘性阻尼系数（模拟摩擦与空气阻力） */

    double speed_rpm = 0.0;
    double angle_ecd = 0.0;
    int16_t cmd_current = 0;
    uint64_t last_cmd_ms = 0;
    bool has_cmd = false;
    int print_div = 0;

    struct timespec next_tick;
    clock_gettime(CLOCK_MONOTONIC, &next_tick);

    while (keep_running)
    {
        /* 1. 非阻塞取走所有已到达的 0x200 控制帧（poll 超时传 0 表示立刻返回） */
        while (true)
        {
            struct pollfd pfd = {
                .fd = fd,
                .events = POLLIN,
                .revents = 0,
            };
            const int ret = poll(&pfd, 1, 0);
            if (ret <= 0 || !(pfd.revents & POLLIN))
            {
                break;
            }

            struct can_frame rx = {0};
            if (read(fd, &rx, sizeof(rx)) == (ssize_t)sizeof(rx) && rx.can_dlc == 8)
            {
                /* 取出 1 号电机电流指令（data[0..1]，大端有符号 16 位） */
                const int16_t raw = (int16_t)((rx.data[0] << 8) | rx.data[1]);
                cmd_current = clamp_i16(raw, CURRENT_RAW_LIMIT);
                last_cmd_ms = now_monotonic_ms();
                has_cmd = true;
            }
        }

        /* 2. 电调看门狗：如果超过 100 ms 没收到控制器指令，自动卸力（电流归零） */
        const uint64_t now_ms = now_monotonic_ms();
        const int16_t active_current =
            (has_cmd && (now_ms - last_cmd_ms < CMD_WATCHDOG_MS)) ? cmd_current : 0;

        /* 3. 更新一阶电机物理状态（欧拉积分） */
        const double accel_rpm_s = k_accel * (double)active_current - damping * speed_rpm;
        speed_rpm += accel_rpm_s * dt;

        /* 编码器角度更新：rpm/60 转/秒 * 8192 刻度/转 * dt，回卷到 [0, 8192) */
        angle_ecd += (speed_rpm / 60.0) * 8192.0 * dt;
        while (angle_ecd >= 8192.0)
        {
            angle_ecd -= 8192.0;
        }
        while (angle_ecd < 0.0)
        {
            angle_ecd += 8192.0;
        }

        const uint16_t ecd_u16 = (uint16_t)angle_ecd;
        const int16_t rpm_i16 = clamp_i16((int)(speed_rpm >= 0.0 ? speed_rpm + 0.5 : speed_rpm - 0.5), 32000);
        const uint8_t temp_c = 25U;

        /* 4. 按 1 kHz 发送 0x201 反馈帧 */
        (void)sim_send_feedback(fd, ecd_u16, rpm_i16, active_current, temp_c);

        /* 每 200 ms 打印一次虚拟电机状态 */
        if (++print_div >= 200)
        {
            print_div = 0;
            printf("[M3508_Sim] cur_in=%5d | speed=%6.1f rpm | angle=%4u\n",
                   active_current, speed_rpm, ecd_u16);
            fflush(stdout);
        }

        /* 5. 绝对时间精确 1 ms 节拍 */
        timespec_add_ms(&next_tick, SIM_PERIOD_MS);
        if (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_tick, NULL) == EINTR)
        {
            break;
        }
    }

    printf("\n[M3508_Sim] 虚拟电机已断电离线。\n");
    close(fd);
    return 0;
}
