cmake_minimum_required(VERSION 3.16)
project(robot_servo_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_executable(robot_servo_controller
    main.cpp
    arm_controller.cpp
    Inverse_motion_alg.cpp
    robot_servo.cpp
    trajectory_planner.cpp
    uart_controller.cpp
    uart_manager.cpp
    udp_socket.cpp
)

target_include_directories(robot_servo_controller PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(robot_servo_controller PRIVATE Threads::Threads)
