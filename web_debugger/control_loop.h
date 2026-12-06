#pragma once

#include "shared_state.h"

#include <atomic>
#include <thread>

/* 100 Hz 控制线程：读反馈 -> 按模式算电流 -> cmd_motor(0x200) -> 写入 SharedState */
class ControlLoop
{
public:
    explicit ControlLoop(SharedState &state) : state_(state) {}
    ~ControlLoop() { stop(); }

    /* 打开 SocketCAN 并启动线程，失败返回 false */
    bool start();
    /* 停止线程，下发 0 电流并关闭 CAN */
    void stop();

private:
    void run();

    SharedState &state_;
    std::atomic<bool> running_{false};
    std::thread thread_;
};
