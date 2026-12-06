#include "http_api.h"

#include "httplib.h"
#include "json.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <thread>

using json = nlohmann::json;

namespace
{
constexpr auto kStreamPeriod = std::chrono::milliseconds(20); /* SSE 50 Hz */

float clampf(float v, float limit) { return std::max(-limit, std::min(v, limit)); }

json sample_to_json(const Sample &s)
{
    return {
        {"seq", s.seq},
        {"t", std::round(s.t_ms * 10.0) / 10.0},
        {"online", s.online},
        {"mode", mode_to_string(s.mode)},
        {"set", s.set},
        {"rpm", s.rpm},
        {"cur_cmd", s.cur_cmd},
        {"cur_fdb", s.cur_fdb},
        {"temp", s.temp},
        {"ecd", s.ecd},
        {"pout", s.pout},
        {"iout", s.iout},
        {"dout", s.dout},
    };
}

/* 生成状态 JSON，调用方必须已持有 state.mtx */
json status_json_locked(const SharedState &st)
{
    const auto hb_age = std::chrono::duration_cast<std::chrono::milliseconds>(
                            SharedState::Clock::now() - st.last_heartbeat)
                            .count();
    return {
        {"online", st.online},
        {"mode", mode_to_string(st.mode)},
        {"iface", st.iface},
        {"rx_fps", std::round(st.rx_fps)},
        {"tx_fps", std::round(st.tx_fps)},
        {"target_rpm", st.target_rpm},
        {"target_current", st.target_current},
        {"pid",
         {{"kp", st.pid.kp},
          {"ki", st.pid.ki},
          {"kd", st.pid.kd},
          {"max_out", st.pid.max_out},
          {"max_iout", st.pid.max_iout}}},
        {"limits", {{"max_current", st.max_current}, {"max_rpm", st.max_rpm}}},
        {"heartbeat_age_ms", hb_age},
        {"event", st.last_event},
    };
}

void reply_json(httplib::Response &res, const json &j, int status = 200)
{
    res.status = status;
    res.set_content(j.dump(), "application/json");
}

void reply_error(httplib::Response &res, const std::string &msg)
{
    reply_json(res, {{"ok", false}, {"error", msg}}, 400);
}

/* 解析请求体为 JSON 对象，失败时直接写好 400 响应 */
bool parse_body(const httplib::Request &req, httplib::Response &res, json *out)
{
    *out = json::parse(req.body, nullptr, false);
    if (out->is_discarded() || !out->is_object())
    {
        reply_error(res, "请求体必须是 JSON 对象");
        return false;
    }
    return true;
}

/* 读取一个有限数值字段 */
bool get_number(const json &j, const char *key, float *out)
{
    auto it = j.find(key);
    if (it == j.end() || !it->is_number()) return false;
    const double v = it->get<double>();
    if (!std::isfinite(v)) return false;
    *out = (float)v;
    return true;
}
} // namespace

bool register_http_api(httplib::Server &svr, SharedState &state,
                       const std::atomic<bool> &running, const std::string &web_dir)
{
    if (!svr.set_mount_point("/", web_dir))
    {
        std::fprintf(stderr, "[Web] 静态文件目录不存在：%s\n", web_dir.c_str());
        return false;
    }

    svr.Get("/api/state", [&state](const httplib::Request &, httplib::Response &res) {
        std::lock_guard<std::mutex> lk(state.mtx);
        json j = status_json_locked(state);
        const uint64_t seq = state.latest_seq();
        auto samples = state.samples_after(seq > 0 ? seq - 1 : 0);
        j["latest"] = samples.empty() ? json(nullptr) : sample_to_json(samples.back());
        reply_json(res, j);
    });

    /* SSE：每 20 ms 把新的采样点打包推给浏览器 */
    svr.Get("/api/stream", [&state, &running](const httplib::Request &, httplib::Response &res) {
        auto last_seq = std::make_shared<uint64_t>(0);
        {
            /* 新连接先补发最近 2 s 的历史，曲线不会从空白开始 */
            std::lock_guard<std::mutex> lk(state.mtx);
            const uint64_t latest = state.latest_seq();
            *last_seq = latest > 200 ? latest - 200 : 0;
        }
        res.set_header("Cache-Control", "no-cache");
        res.set_header("X-Accel-Buffering", "no");
        res.set_chunked_content_provider(
            "text/event-stream",
            [&state, &running, last_seq](size_t, httplib::DataSink &sink) {
                if (!running)
                {
                    sink.done();
                    return true;
                }
                json msg;
                {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    msg = status_json_locked(state);
                    json arr = json::array();
                    for (const auto &s : state.samples_after(*last_seq)) arr.push_back(sample_to_json(s));
                    *last_seq = state.latest_seq();
                    msg["samples"] = std::move(arr);
                }
                const std::string chunk = "data: " + msg.dump() + "\n\n";
                if (!sink.write(chunk.data(), chunk.size())) return false; /* 浏览器已断开 */
                std::this_thread::sleep_for(kStreamPeriod);
                return true;
            });
    });

    svr.Post("/api/mode", [&state](const httplib::Request &req, httplib::Response &res) {
        json body;
        if (!parse_body(req, res, &body)) return;
        Mode m;
        if (!body.contains("mode") || !body["mode"].is_string() ||
            !mode_from_string(body["mode"].get<std::string>(), &m))
        {
            return reply_error(res, "mode 必须是 stop / current / speed");
        }
        std::lock_guard<std::mutex> lk(state.mtx);
        if (state.mode != m)
        {
            state.mode = m;
            state.pid_dirty = true; /* 切模式清积分 */
        }
        state.last_heartbeat = SharedState::Clock::now();
        state.last_event.clear();
        reply_json(res, {{"ok", true}, {"mode", mode_to_string(m)}});
    });

    svr.Post("/api/target", [&state](const httplib::Request &req, httplib::Response &res) {
        json body;
        if (!parse_body(req, res, &body)) return;
        float v = 0.0f;
        std::lock_guard<std::mutex> lk(state.mtx);
        bool any = false;
        if (get_number(body, "rpm", &v))
        {
            state.target_rpm = clampf(v, state.max_rpm);
            any = true;
        }
        if (get_number(body, "current", &v))
        {
            state.target_current = clampf(v, state.max_current);
            any = true;
        }
        if (!any) return reply_error(res, "需要数值字段 rpm 或 current");
        reply_json(res, {{"ok", true}, {"target_rpm", state.target_rpm}, {"target_current", state.target_current}});
    });

    svr.Post("/api/pid", [&state](const httplib::Request &req, httplib::Response &res) {
        json body;
        if (!parse_body(req, res, &body)) return;
        std::lock_guard<std::mutex> lk(state.mtx);
        PidParams p = state.pid;
        float v = 0.0f;
        if (get_number(body, "kp", &v)) p.kp = v;
        if (get_number(body, "ki", &v)) p.ki = v;
        if (get_number(body, "kd", &v)) p.kd = v;
        if (get_number(body, "max_out", &v)) p.max_out = std::fabs(v);
        if (get_number(body, "max_iout", &v)) p.max_iout = std::fabs(v);
        p.max_out = std::min(p.max_out, state.max_current); /* PID 输出限幅不能超过服务端电流上限 */
        p.max_iout = std::min(p.max_iout, p.max_out);
        state.pid = p;
        state.pid_dirty = true; /* 改参数清积分 */
        reply_json(res, {{"ok", true},
                         {"pid",
                          {{"kp", p.kp}, {"ki", p.ki}, {"kd", p.kd}, {"max_out", p.max_out}, {"max_iout", p.max_iout}}}});
    });

    svr.Post("/api/estop", [&state](const httplib::Request &, httplib::Response &res) {
        std::lock_guard<std::mutex> lk(state.mtx);
        state.mode = Mode::Stop;
        state.pid_dirty = true;
        state.last_event = "已急停";
        std::printf("[Web] 网页触发急停\n");
        reply_json(res, {{"ok", true}});
    });

    svr.Post("/api/heartbeat", [&state](const httplib::Request &, httplib::Response &res) {
        std::lock_guard<std::mutex> lk(state.mtx);
        state.last_heartbeat = SharedState::Clock::now();
        reply_json(res, {{"ok", true}});
    });

    return true;
}
