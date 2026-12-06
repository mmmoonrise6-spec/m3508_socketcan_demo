cmake_minimum_required(VERSION 3.16)
project(m3508_socketcan C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)

add_executable(step2_demo
    app_can.c
    step2_demo.c
)
target_compile_options(step2_demo PRIVATE -Wall -Wextra)
target_link_libraries(step2_demo PRIVATE Threads::Threads)
