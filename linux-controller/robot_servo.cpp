/**
 * @file robot_servo.cpp
 * @brief 机械臂指令生成与串口发送函数实现
 */

#include "robot_servo.h"
#include "Inverse_motion_alg.h"
#include <cstdio>
#include <iostream>

// 局部限位常量（与 JointLimits 保持一致）
namespace {
    const double T1_MIN = -135.0, T1_MAX = 135.0;
    const double T2_MIN = -90.0,  T2_MAX = 90.0;
    const double T3_MIN = -133.5, T3_MAX = 136.5;
    const double T4_MIN = -90.0,  T4_MAX = 180.0;
}

std::string generate_move_command(double x, double y, double z, double attitude,
                                  double angle5, double angle6, int timeMs) {
    double t1, t2, t3, t4;
    bool solved = false;

    // 尝试肘部向上
    if (arm_ik(x, y, z, attitude, true, t1, t2, t3, t4)) {
        if (t1 >= T1_MIN && t1 <= T1_MAX &&
            t2 >= T2_MIN && t2 <= T2_MAX &&
            t3 >= T3_MIN && t3 <= T3_MAX &&
            t4 >= T4_MIN && t4 <= T4_MAX)
            solved = true;
    }
    // 若失败，尝试肘部向下
    if (!solved && arm_ik(x, y, z, attitude, false, t1, t2, t3, t4)) {
        if (t1 >= T1_MIN && t1 <= T1_MAX &&
            t2 >= T2_MIN && t2 <= T2_MAX &&
            t3 >= T3_MIN && t3 <= T3_MAX &&
            t4 >= T4_MIN && t4 <= T4_MAX)
            solved = true;
    }

    if (!solved) {
        std::cerr << "[错误] 逆运动学无解（两种肘部解均失败或超出限位）" << std::endl;
        return "";
    }

    char buf[128];
    snprintf(buf, sizeof(buf), "#A,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d",
             t1, t2, t3, t4, angle5, angle6, timeMs);
    return std::string(buf);
}

std::string generate_gripper_rotate_command(double angle, int timeMs) {
    char buf[64];
    snprintf(buf, sizeof(buf), "#S,4,%.1f,%d", angle, timeMs);
    return std::string(buf);
}

std::string generate_gripper_close_command(double angle, int timeMs) {
    char buf[64];
    snprintf(buf, sizeof(buf), "#S,5,%.1f,%d", angle, timeMs);
    return std::string(buf);
}

std::string generate_stop_command(int index) {
    char buf[32];
    snprintf(buf, sizeof(buf), "#P,%d", index);
    return std::string(buf);
}

std::string generate_stopall_command() {
    return "#PALL";
}

std::string generate_query_command(int index) {
    char buf[32];
    snprintf(buf, sizeof(buf), "#Q,%d", index);
    return std::string(buf);
}

std::string generate_queryall_command() {
    return "#QALL";
}

bool send_command(UartController* uart, const std::string& cmd) {
    if (cmd.empty()) return false;
    std::string full = cmd + "\r\n";
    if (!uart->sendRaw(full)) {
        std::cerr << "[错误] 发送失败: " << full;
        return false;
    }
    // 发送成功不打印日志
    return true;
}