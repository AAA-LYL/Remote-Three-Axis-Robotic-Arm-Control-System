/**
 * @file robot_servo.h
 * @brief 机械臂指令生成与发送接口
 */

#ifndef ROBOT_SERVO_H
#define ROBOT_SERVO_H

#include <string>
#include "uart_controller.h"

std::string generate_move_command(double x, double y, double z, double attitude,
                                  double angle5, double angle6, int timeMs);
std::string generate_gripper_rotate_command(double angle, int timeMs);
std::string generate_gripper_close_command(double angle, int timeMs);
std::string generate_stop_command(int index);
std::string generate_stopall_command();
std::string generate_query_command(int index);
std::string generate_queryall_command();
bool send_command(UartController* uart, const std::string& cmd);

#endif // ROBOT_SERVO_H