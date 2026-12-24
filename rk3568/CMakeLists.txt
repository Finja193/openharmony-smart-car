cmake_minimum_required(VERSION 3.16)
project(rk3568_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(rk3568_bridge
    src/main.cpp
    src/frame.cpp
    src/queue.cpp
    src/grid.cpp
    src/predict.cpp
    src/glb.cpp
    src/udp_rx.cpp src/http.cpp src/webui.cpp src/tui.cpp src/multifield.cpp
    src/volume.cpp
)

target_include_directories(rk3568_bridge PRIVATE src)

find_package(Threads REQUIRED)
target_link_libraries(rk3568_bridge PRIVATE Threads::Threads)
