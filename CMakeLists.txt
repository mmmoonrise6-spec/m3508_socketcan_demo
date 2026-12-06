cmake_minimum_required(VERSION 3.16)
project(m3508_socketcan C)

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
