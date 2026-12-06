#ifndef M3508_SOCKETCAN_APP_CAN_H
#define M3508_SOCKETCAN_APP_CAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 与 STM32 工程里的 motor_measure_t 完全一致 */
typedef struct
{
    uint16_t angle_ecd;
    int16_t speed_rpm;
    int16_t current_raw;
    int16_t temperate;
} motor_measure_t;

/* 对应 STM32 的 MX_CAN1_Init() + can_filter_init()：
 * 打开 SocketCAN、配置 0x201 过滤器、绑定接口，并启动后台接收线程 */
int app_can_init(const char *ifname);

/* 停止后台接收线程并关闭 SocketCAN */
void app_can_close(void);

/* 对应 STM32 的 motor_3508_get_feedback()：
 * 线程安全地读取最新电机反馈，并自动做 50 ms 掉线检测 */
bool motor_3508_get_feedback(motor_measure_t *feedback);

/* 对应 STM32 的 cmd_motor()：打包并发送一帧 4 电机电流控制报文 */
int cmd_motor(uint32_t stdid, int16_t motor1, int16_t motor2,
              int16_t motor3, int16_t motor4);

/* 累计收到的有效 0x201 反馈帧数（用于统计接收帧率） */
uint32_t app_can_rx_count(void);

#ifdef __cplusplus
}
#endif

#endif // M3508_SOCKETCAN_APP_CAN_H
