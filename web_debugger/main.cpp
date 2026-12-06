#include "control_loop.h"
#include "http_api.h"
#include "shared_state.h"

#include "httplib.h"

#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

namespace
{
volatile std::sig_atomic_t g_stop_requested = 0;

void handle_exit_signal(int) { g_stop_requested = 1; }

void print_usage(const char *prog)
{
    std::printf(
        "用法: %s [选项]\n"
        "  --iface <名称>        CAN 接口（默认 vcan0）\n"
        "  --host <地址>         监听地址（默认 127.0.0.1，仅本机可访问）\n"
        "  --port <端口>         HTTP 端口（默认 8080）\n"
        "  --web <目录>          前端静态文件目录（默认 ./web）\n"
        "  --max-current <值>    电流指令上限（默认 3000，协议上限 16384）\n"
        "  --max-rpm <值>        目标转速上限（默认 3000）\n"
        "  --heartbeat-ms <值>   网页心跳超时（默认 1000 ms）\n",
        prog);
}
} // namespace

int main(int argc, char *argv[])
{
    std::setvbuf(stdout, nullptr, _IOLBF, 0); /* 输出重定向到文件时也按行刷新 */

    SharedState state;
    state.iface = "vcan0";
    std::string host = "127.0.0.1";
    int port = 8080;
    std::string web_dir = "./web";

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        auto next = [&](void) -> const char * {
            if (i + 1 >= argc)
            {
                std::fprintf(stderr, "参数 %s 缺少取值\n", arg.c_str());
                std::exit(1);
            }
            return argv[++i];
        };
        if (arg == "--iface") state.iface = next();
        else if (arg == "--host") host = next();
        else if (arg == "--port") port = std::atoi(next());
        else if (arg == "--web") web_dir = next();
        else if (arg == "--max-current") state.max_current = std::strtof(next(), nullptr);
        else if (arg == "--max-rpm") state.max_rpm = std::strtof(next(), nullptr);
        else if (arg == "--heartbeat-ms") state.heartbeat_timeout_ms = std::atoi(next());
        else
        {
            print_usage(argv[0]);
            return (arg == "-h" || arg == "--help") ? 0 : 1;
        }
    }
    if (state.max_current <= 0.0f || state.max_current > 16384.0f) state.max_current = 3000.0f;
    if (state.max_rpm <= 0.0f) state.max_rpm = 3000.0f;
    if (state.heartbeat_timeout_ms < 200) state.heartbeat_timeout_ms = 200;
    state.pid.max_out = std::min(state.pid.max_out, state.max_current);

    std::signal(SIGINT, handle_exit_signal);
    std::signal(SIGTERM, handle_exit_signal);

    std::atomic<bool> running{true};
    httplib::Server svr;
    /* httplib 默认开 SO_REUSEPORT，会让两个 m3508_web 静默共用同一端口（= 两个主控抢 0x200）。
     * 这里只保留 SO_REUSEADDR，第二个实例会因端口被占用而直接退出。 */
    svr.set_socket_options([](socket_t sock) {
        int yes = 1;
        setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    });
    if (!register_http_api(svr, state, running, web_dir)) return 1;
    if (!svr.bind_to_port(host, port))
    {
        std::fprintf(stderr, "[Web] 无法监听 %s:%d（端口被占用？）\n", host.c_str(), port);
        return 1;
    }

    ControlLoop loop(state);
    if (!loop.start()) return 1;

    std::thread http_thread([&svr] { svr.listen_after_bind(); });
    std::printf("[Web] 调试界面已启动：http://%s:%d  (CAN: %s，电流上限 ±%.0f，启动模式 STOP)\n",
                host == "0.0.0.0" ? "127.0.0.1" : host.c_str(), port, state.iface.c_str(), state.max_current);
    std::printf("[Web] 注意：不要同时运行 m3508_controller（两个主控会抢 0x200）。按 Ctrl+C 退出。\n");
    std::fflush(stdout);

    while (!g_stop_requested) std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::printf("\n[Web] 收到退出信号，正在关闭...\n");
    running = false; /* 先让 SSE 连接结束 */
    svr.stop();
    if (http_thread.joinable()) http_thread.join();
    loop.stop();     /* 停控制线程 -> 发 0 电流 -> 关 CAN */
    std::printf("[Web] 已安全退出\n");
    return 0;
}
