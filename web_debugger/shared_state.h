#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

/* 控制模式：启动时默认 STOP */
enum class Mode
{
    Stop,
    Current, /* 开环电流 */
    Speed,   /* 速度闭环 */
};

inline const char *mode_to_string(Mode m)
{
    switch (m)
    {
    case Mode::Current: return "current";
    case Mode::Speed: return "speed";
    default: return "stop";
    }
}

inline bool mode_from_string(const std::string &s, Mode *out)
{
    if (s == "stop") { *out = Mode::Stop; return true; }
    if (s == "current") { *out = Mode::Current; return true; }
    if (s == "speed") { *out = Mode::Speed; return true; }
    return false;
}

struct PidParams
{
    float kp = 4.0f;
    float ki = 0.2f;
    float kd = 0.0f;
    float max_out = 1000.0f;
    float max_iout = 300.0f;
};

/* 每个控制周期（10 ms）记录一个采样点 */
struct Sample
{
    uint64_t seq = 0;    /* 单调递增序号，SSE 用它判断哪些点还没推送 */
    double t_ms = 0.0;   /* 相对程序启动的时间 */
    bool online = false;
    Mode mode = Mode::Stop;
    float set = 0.0f;    /* 目标值（速度模式为 rpm，电流模式为电流） */
    float rpm = 0.0f;
    float cur_cmd = 0.0f;
    int cur_fdb = 0;
    int temp = 0;
    int ecd = 0;
    float pout = 0.0f, iout = 0.0f, dout = 0.0f;
};

/* 控制线程与 HTTP 线程之间共享的所有数据，全部由 mtx 保护 */
class SharedState
{
public:
    using Clock = std::chrono::steady_clock;
    static constexpr size_t kHistory = 1000; /* 保留最近 10 s 的采样 */

    mutable std::mutex mtx;

    /* ---- 由 HTTP 写、控制线程读 ---- */
    Mode mode = Mode::Stop;
    float target_rpm = 0.0f;
    float target_current = 0.0f;
    PidParams pid;
    bool pid_dirty = true;           /* 参数或模式变化后置位，控制线程据此重置 PID */
    Clock::time_point last_heartbeat = Clock::now();
    std::string last_event;          /* 最近一次安全事件，例如“心跳超时，已停机” */

    /* ---- 由控制线程写、HTTP 读 ---- */
    bool online = false;
    float rx_fps = 0.0f;
    float tx_fps = 0.0f;

    /* ---- 配置（启动后只读） ---- */
    std::string iface;
    float max_current = 3000.0f;
    float max_rpm = 3000.0f;
    int heartbeat_timeout_ms = 1000;

    void push_sample(Sample s)
    {
        s.seq = ++seq_;
        ring_[s.seq % kHistory] = s;
    }

    /* 取出 seq > after 的样本（最多 kHistory 个），调用方必须已持有 mtx */
    std::vector<Sample> samples_after(uint64_t after) const
    {
        std::vector<Sample> out;
        if (seq_ == 0) return out;
        uint64_t first = after + 1;
        if (seq_ >= kHistory && first < seq_ - kHistory + 1) first = seq_ - kHistory + 1;
        for (uint64_t i = first; i <= seq_; ++i) out.push_back(ring_[i % kHistory]);
        return out;
    }

    uint64_t latest_seq() const { return seq_; }

private:
    uint64_t seq_ = 0;
    std::array<Sample, kHistory> ring_{};
};
