#include "app_can.h"

#include <errno.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define MOTOR_3508_FEEDBACK_TIMEOUT_MS 50ULL

static int can_fd = -1;

/* 后台接收线程相关状态 */
static pthread_t rx_thread;
static bool rx_thread_started = false;
static bool rx_running = false;

/* 保护共享状态（电机反馈快照 + 线程运行标志）的互斥锁
 * 对应 STM32 里的 __disable_irq() / __set_PRIMASK() 临界区 */
static pthread_mutex_t feedback_mutex = PTHREAD_MUTEX_INITIALIZER;
static motor_measure_t motor_3508_measure;
static uint64_t motor_3508_feedback_tick_ms = 0;
static bool motor_3508_feedback_valid = false;
static uint32_t rx_frame_count = 0; /* 累计收到的有效 0x201 帧数（Web 调试器用来算帧率） */

static bool is_rx_running(void)
{
    pthread_mutex_lock(&feedback_mutex);
    const bool running = rx_running;
    pthread_mutex_unlock(&feedback_mutex);
    return running;
}

static void set_rx_running(bool running)
{
    pthread_mutex_lock(&feedback_mutex);
    rx_running = running;
    pthread_mutex_unlock(&feedback_mutex);
}

/* 对应 STM32 的 HAL_GetTick()：返回单调递增的毫秒数，不受系统改时间/NTP 影响 */
static uint64_t now_monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

/* 后台接收线程：对应 STM32 的 HAL_CAN_RxFifo0MsgPendingCallback() 中断回调 */
static void *can_rx_thread_fn(void *arg)
{
    (void)arg;

    while (is_rx_running())
    {
        /* 用 poll() 最多等 100 ms，避免退出时永久卡死在阻塞 read() 里 */
        struct pollfd pfd = {
            .fd = can_fd,
            .events = POLLIN,
            .revents = 0,
        };

        const int ret = poll(&pfd, 1, 100);
        if (ret < 0)
        {
            if (errno == EINTR)
            {
                continue; /* 被信号打断，继续检查 rx_running */
            }
            perror("poll(can_fd)");
            break;
        }
        if (ret == 0)
        {
            continue; /* 100 ms 内没收到报文，回到循环头重新检查是否要退出 */
        }

        if (pfd.revents & POLLIN)
        {
            struct can_frame frame = {0};
            const ssize_t nbytes = read(can_fd, &frame, sizeof(frame));
            if (nbytes < 0)
            {
                if (errno == EINTR)
                {
                    continue;
                }
                perror("read(can_frame)");
                break;
            }
            if (nbytes != (ssize_t)sizeof(frame) || frame.can_dlc != 8)
            {
                continue;
            }

            /* 协议解包：与 STM32 完全一致 */
            const uint16_t angle_ecd = (uint16_t)((frame.data[0] << 8) | frame.data[1]);
            if (angle_ecd > 8191U)
            {
                continue;
            }

            const int16_t speed_rpm = (int16_t)((frame.data[2] << 8) | frame.data[3]);
            const int16_t current_raw = (int16_t)((frame.data[4] << 8) | frame.data[5]);
            const int16_t temperate = frame.data[6];
            const uint64_t tick_ms = now_monotonic_ms();

            /* 加锁整体写入快照，防止主线程读到“一半旧帧一半新帧” */
            pthread_mutex_lock(&feedback_mutex);
            motor_3508_measure.angle_ecd = angle_ecd;
            motor_3508_measure.speed_rpm = speed_rpm;
            motor_3508_measure.current_raw = current_raw;
            motor_3508_measure.temperate = temperate;
            motor_3508_feedback_tick_ms = tick_ms;
            motor_3508_feedback_valid = true;
            rx_frame_count++;
            pthread_mutex_unlock(&feedback_mutex);
        }
    }

    return NULL;
}

int app_can_init(const char *ifname)
{
    if (can_fd >= 0 || ifname == NULL)
    {
        return -1;
    }

    /* 1. 创建 CAN 原始套接字 */
    const int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0)
    {
        perror("socket(PF_CAN)");
        return -1;
    }

    /* 2. 网卡名转索引号 ifindex */
    struct ifreq ifr = {0};
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0)
    {
        perror("ioctl(SIOCGIFINDEX)");
        close(fd);
        return -1;
    }

    /* 3. 配置内核过滤器：只放行 11 位标准数据帧 0x201 */
    struct can_filter rfilter = {
        .can_id = 0x201U,
        .can_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG,
    };
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter)) < 0)
    {
        perror("setsockopt(CAN_RAW_FILTER)");
        close(fd);
        return -1;
    }

    /* 4. 绑定到指定 CAN 接口 */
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

    /* 5. 初始化反馈状态并启动后台接收线程（对应开启 RX0 中断） */
    pthread_mutex_lock(&feedback_mutex);
    memset(&motor_3508_measure, 0, sizeof(motor_3508_measure));
    motor_3508_feedback_tick_ms = 0;
    motor_3508_feedback_valid = false;
    rx_running = true;
    pthread_mutex_unlock(&feedback_mutex);

    can_fd = fd;
    if (pthread_create(&rx_thread, NULL, can_rx_thread_fn, NULL) != 0)
    {
        perror("pthread_create(can_rx_thread)");
        set_rx_running(false);
        close(can_fd);
        can_fd = -1;
        return -1;
    }
    rx_thread_started = true;

    return 0;
}

void app_can_close(void)
{
    if (rx_thread_started)
    {
        /* 通知后台线程退出，并等待它完全结束，再关闭 fd */
        set_rx_running(false);
        pthread_join(rx_thread, NULL);
        rx_thread_started = false;
    }

    if (can_fd >= 0)
    {
        close(can_fd);
        can_fd = -1;
    }
}

bool motor_3508_get_feedback(motor_measure_t *feedback)
{
    if (feedback == NULL)
    {
        return false;
    }

    /* 对应 STM32 的 __disable_irq() / __set_PRIMASK()：加锁拿一致性快照 */
    pthread_mutex_lock(&feedback_mutex);

    const uint64_t now_ms = now_monotonic_ms();
    const bool fresh = motor_3508_feedback_valid &&
        (now_ms - motor_3508_feedback_tick_ms < MOTOR_3508_FEEDBACK_TIMEOUT_MS);

    if (fresh)
    {
        *feedback = motor_3508_measure;
    }
    else
    {
        motor_3508_feedback_valid = false;
    }

    pthread_mutex_unlock(&feedback_mutex);
    return fresh;
}

uint32_t app_can_rx_count(void)
{
    pthread_mutex_lock(&feedback_mutex);
    const uint32_t count = rx_frame_count;
    pthread_mutex_unlock(&feedback_mutex);
    return count;
}

int cmd_motor(uint32_t stdid, int16_t motor1, int16_t motor2,
              int16_t motor3, int16_t motor4)
{
    if (can_fd < 0)
    {
        return -1;
    }

    struct can_frame frame = {0};
    frame.can_id = stdid & CAN_SFF_MASK;
    frame.can_dlc = 8;

    frame.data[0] = (uint8_t)((uint16_t)motor1 >> 8);
    frame.data[1] = (uint8_t)motor1;
    frame.data[2] = (uint8_t)((uint16_t)motor2 >> 8);
    frame.data[3] = (uint8_t)motor2;
    frame.data[4] = (uint8_t)((uint16_t)motor3 >> 8);
    frame.data[5] = (uint8_t)motor3;
    frame.data[6] = (uint8_t)((uint16_t)motor4 >> 8);
    frame.data[7] = (uint8_t)motor4;

    const ssize_t nbytes = write(can_fd, &frame, sizeof(frame));
    if (nbytes != (ssize_t)sizeof(frame))
    {
        perror("write(can_frame)");
        return -1;
    }
    return 0;
}
