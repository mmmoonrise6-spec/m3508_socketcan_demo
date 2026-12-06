#pragma once

#include "shared_state.h"

#include <atomic>
#include <string>

namespace httplib
{
class Server;
}

/* 注册所有 REST / SSE 路由以及静态文件目录 */
bool register_http_api(httplib::Server &svr, SharedState &state,
                       const std::atomic<bool> &running, const std::string &web_dir);
