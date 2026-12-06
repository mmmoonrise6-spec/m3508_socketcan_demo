#include "app_can.h"

#include <stdio.h>

int main(int argc, char *argv[])
{
    const char *ifname = (argc > 1) ? argv[1] : "vcan0";

    if (app_can_init(ifname) != 0)
    {
        return 1;
    }
    printf("[Step1] 已绑定到 %s，准备发送 0x200 控制帧 (motor1=500)...\n", ifname);

    if (cmd_motor(0x200, 500, 0, 0, 0) != 0)
    {
        app_can_close();
        return 1;
    }
    printf("[Step1] 发送成功！现在阻塞等待一帧 0x201 电机反馈...\n");
    printf("        提示：可以在另一个终端执行：\n");
    printf("        cansend %s 201#0F00012C00641900\n", ifname);

    motor_measure_t fb = {0};
    if (app_can_read_one_feedback(&fb) == 0)
    {
        printf("[Step1] 收到并解码 0x201 反馈：\n");
        printf("        angle_ecd   = %u (0~8191)\n", fb.angle_ecd);
        printf("        speed_rpm   = %d rpm\n", fb.speed_rpm);
        printf("        current_raw = %d\n", fb.current_raw);
        printf("        temperate   = %d C\n", fb.temperate);
    }

    app_can_close();
    return 0;
}
