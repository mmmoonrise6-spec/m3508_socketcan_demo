cmake_minimum_required(VERSION 3.16)
project(m3508_socketcan C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)

add_executable(step2_demo
    app/app_can.c
    app/step2_demo.c
)
target_include_directories(step2_demo PRIVATE app)
target_compile_definitions(step2_demo PRIVATE _DEFAULT_SOURCE)
target_compile_options(step2_demo PRIVATE -Wall -Wextra)
target_link_libraries(step2_demo PRIVATE Threads::Threads)

add_executable(m3508_controller
    app/app_can.c
    app/pid.c
    app/motor_task.c
    app/main.c
)
target_include_directories(m3508_controller PRIVATE app)
target_compile_definitions(m3508_controller PRIVATE _DEFAULT_SOURCE)
target_compile_options(m3508_controller PRIVATE -Wall -Wextra)
target_link_libraries(m3508_controller PRIVATE Threads::Threads)

add_executable(m3508_sim
    app/m3508_sim.c
)
target_compile_definitions(m3508_sim PRIVATE _DEFAULT_SOURCE)
target_compile_options(m3508_sim PRIVATE -Wall -Wextra)

# ---------------- Step 5：Web 调试界面（cpp-httplib + nlohmann/json） ----------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(m3508_web
    app/app_can.c
    app/pid.c
    web_debugger/control_loop.cpp
    web_debugger/http_api.cpp
    web_debugger/main.cpp
)
target_include_directories(m3508_web PRIVATE app web_debugger)
# 第三方单头文件作为 SYSTEM 目录，避免它们的警告淹没自己的代码
target_include_directories(m3508_web SYSTEM PRIVATE third_party)
target_compile_definitions(m3508_web PRIVATE _DEFAULT_SOURCE CPPHTTPLIB_THREAD_POOL_COUNT=8)
target_compile_options(m3508_web PRIVATE -Wall -Wextra)
target_link_libraries(m3508_web PRIVATE Threads::Threads)
