#include "control_loop.h"

#include "app_can.h"
#include "pid.h"

#include <algorithm>
#include <cstdio>

namespace
{
constexpr auto kPeriod = std::chrono::milliseconds(10); /* 100 Hz */

float clampf(float v, float limit) { return std::max(-limit, std::min(v, limit)); }
} // namespace

bool ControlLoop::start()
{
    if (running_) return true;
    if (app_can_init(state_.iface.c_str()) != 0)
    {
        std::fprintf(stderr, "[Web] 初始化 SocketCAN (%s) 失败\n", state_.iface.c_str());
        return false;
    }
    running_ = true;
    thread_ = std::thread(&ControlLoop::run, this);
    return true;
}

void ControlLoop::stop()
{
    if (!running_.exchange(false)) return;
    if (thread_.joinable()) thread_.join();
    /* 实机安全习惯：退出前显式发一帧 0 电流 */
    (void)cmd_motor(0x200, 0, 0, 0, 0);
    app_can_close();
    std::printf("[Web] 控制线程已停止，已下发 0 电流并关闭 CAN\n");
}

void ControlLoop::run()
{
    using Clock = SharedState::Clock;
    pid_type_def pid{};
    motor_measure_t fb{};
    bool had_feedback = false;

    const auto t0 = Clock::now();
    auto next_tick = t0;
    auto fps_window = t0;
    uint32_t rx_count_prev = app_can_rx_count();
    uint32_t tx_count = 0;

    while (running_)
    {
        const bool online = motor_3508_get_feedback(&fb);
        const auto now = Clock::now();

        Sample s;
        s.t_ms = std::chrono::duration<double, std::milli>(now - t0).count();
        s.online = online;
        s.rpm = online ? (float)fb.speed_rpm : 0.0f;
        s.cur_fdb = online ? fb.current_raw : 0;
        s.temp = online ? fb.temperate : 0;
        s.ecd = online ? fb.angle_ecd : 0;

        float give = 0.0f;
        {
            std::lock_guard<std::mutex> lk(state_.mtx);

            /* 网页心跳看门狗：非 STOP 模式下太久没收到心跳 -> 自动停机 */
            if (state_.mode != Mode::Stop &&
                now - state_.last_heartbeat > std::chrono::milliseconds(state_.heartbeat_timeout_ms))
            {
                state_.mode = Mode::Stop;
                state_.pid_dirty = true;
                state_.last_event = "网页心跳超时，已自动停机";
                std::printf("[Web] %s\n", state_.last_event.c_str());
            }

            /* 参数/模式变化，或反馈刚掉线 -> 重新初始化 PID（清积分，防止猛冲） */
            if (state_.pid_dirty || (had_feedback && !online))
            {
                const float gains[3] = {state_.pid.kp, state_.pid.ki, state_.pid.kd};
                PID_init(&pid, gains, state_.pid.max_out, state_.pid.max_iout);
                state_.pid_dirty = false;
            }

            s.mode = state_.mode;
            switch (state_.mode)
            {
            case Mode::Speed:
                s.set = state_.target_rpm;
                if (online) give = PID_calc(&pid, s.rpm, s.set);
                break;
            case Mode::Current:
                s.set = state_.target_current;
                give = online ? state_.target_current : 0.0f;
                break;
            default:
                break;
            }
            /* 最终输出再做一次服务端限幅，前端传多大都没用 */
            give = clampf(give, state_.max_current);
        }
        had_feedback = online;

        if (cmd_motor(0x200, (int16_t)give, 0, 0, 0) == 0) ++tx_count;

        s.cur_cmd = give;
        s.pout = pid.Pout;
        s.iout = pid.Iout;
        s.dout = pid.Dout;

        /* 每秒统计一次收发帧率 */
        float rx_fps = -1.0f, tx_fps = -1.0f;
        const double win = std::chrono::duration<double>(now - fps_window).count();
        if (win >= 1.0)
        {
            const uint32_t rx_now = app_can_rx_count();
            rx_fps = (float)((rx_now - rx_count_prev) / win);
            tx_fps = (float)(tx_count / win);
            rx_count_prev = rx_now;
            tx_count = 0;
            fps_window = now;
        }

        {
            std::lock_guard<std::mutex> lk(state_.mtx);
            state_.online = online;
            if (rx_fps >= 0.0f)
            {
                state_.rx_fps = rx_fps;
                state_.tx_fps = tx_fps;
            }
            state_.push_sample(s);
        }

        /* 绝对时间定时，等价于 osDelayUntil()，不累积漂移 */
        next_tick += kPeriod;
        std::this_thread::sleep_until(next_tick);
    }
}
