/**
 * @file main.cpp
 * @brief 机械臂双模式控制程序主入口
 *        人脸追踪模式下：UDP状态正常发送但不打印日志，仅打印串口3接收和处理结果
 *        注意：串口3左右指令已交换（l->右转，r->左转），上下指令不变
 */

#include <iostream>
#include <string>
#include <sstream>
#include <vector>
#include <chrono>
#include <unistd.h>
#include <sys/select.h>
#include <cstdio>
#include <atomic>
#include <mutex>
#include <array>
#include <cmath>

#include "robot_servo.h"
#include "uart_controller.h"
#include "uart_manager.h"
#include "Inverse_motion_alg.h"
#include "udp_socket.h"
#include "arm_controller.h"
#include "msg_queue.h"

using namespace std;

// ==================== 端口宏定义 ====================
#define LOCAL_UDP_PORT   10086
#define TARGET_UDP_PORT  12345
#define REMOTE_IP        "192.168.124.27"

// ==================== 全局对象 ====================
static atomic<bool> exit_flag(false);
MsgQueue<string> udp_queue;

static string g_remote_ip = "";
static uint16_t g_remote_port = 0;
static mutex g_remote_mutex;
static UdpSocket* g_udp = nullptr;
static ArmController* g_armCtrl = nullptr;
static UartController* g_uart2_ptr = nullptr;

static mutex g_servo_mutex;
static array<double, 6> g_servo_angles = {0};
static bool g_angles_valid = false;
static string g_serial_line_buf;

static bool g_query_pending = false;
static bool g_servo_reply_ready = false;
static chrono::steady_clock::time_point g_query_sent_time;

static bool g_virtual_initialized = false;

// 串口3命令缓冲区（以 '#' 作为结束符）
static string g_uart3_cmd_buf;

// ==================== 正运动学辅助 ====================
static ArmState computeForwardKinematics(const array<double,6>& angles) {
    const double L1 = 7.0, L2 = 10.5, L3 = 9.5, L4 = 16.0;
    const double PI = 3.141592653589793;
    double t1_rad = angles[0] * PI / 180.0;
    double t2_rad = angles[1] * PI / 180.0;
    double t23_rad = (angles[1] + angles[2]) * PI / 180.0;
    double t234_rad = (angles[1] + angles[2] + angles[3]) * PI / 180.0;

    double Rw = L2 * sin(t2_rad) + L3 * sin(t23_rad);
    double Wz = L1 + L2 * cos(t2_rad) + L3 * cos(t23_rad);
    double R = Rw + L4 * sin(t234_rad);
    double x = R * cos(t1_rad);
    double y = R * sin(t1_rad);
    double z = Wz + L4 * cos(t234_rad);
    double attitude = angles[1] + angles[2] + angles[3];

    ArmState state;
    state.x = x; state.y = y; state.z = z;
    state.attitude = attitude;
    state.t1 = angles[0]; state.t2 = angles[1]; state.t3 = angles[2]; state.t4 = angles[3];
    state.angle5 = angles[4]; state.angle6 = angles[5];
    state.R = R;
    state.elbow_up = true;
    return state;
}

// ==================== 串口回调 ====================
void onReceive(UartController* uart, const char* data, int len) {
    string device = uart->getDevice();
    if (device != "/dev/ttymxc1" && device != "/dev/ttymxc2") {
        cout << "\n[UART] " << string(data, len) << endl;
        cout << "> " << flush;
        return;
    }

    // 串口2：舵机状态回复（不主动打印）
    if (device == "/dev/ttymxc1") {
        lock_guard<mutex> lock(g_servo_mutex);
        g_serial_line_buf.append(data, len);
        size_t pos;
        while ((pos = g_serial_line_buf.find('\n')) != string::npos) {
            string line = g_serial_line_buf.substr(0, pos);
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            g_serial_line_buf.erase(0, pos + 1);
            if (line.empty()) continue;
            if (line.substr(0,3) == "#RA") {
                stringstream ss(line.substr(3));
                char comma;
                array<double,6> angles;
                bool ok = true;
                for (int i=0; i<6; ++i) {
                    if (!(ss >> comma >> angles[i])) { ok = false; break; }
                }
                if (ok) {
                    g_servo_angles = angles;
                    g_servo_reply_ready = true;
                    g_angles_valid = true;
                    if (!g_virtual_initialized && g_armCtrl) {
                        ArmState initState = computeForwardKinematics(angles);
                        g_armCtrl->setInitialState(initState);
                        g_virtual_initialized = true;
                        cout << "[INFO] 已根据从机实际角度初始化虚拟状态" << endl;
                    }
                }
            }
        }
        return;
    }

    // 串口3：人脸追踪指令，以 '#' 作为命令结束符
    if (device == "/dev/ttymxc2") {
        g_uart3_cmd_buf.append(data, len);
        size_t pos;
        while ((pos = g_uart3_cmd_buf.find('#')) != string::npos) {
            string cmd = g_uart3_cmd_buf.substr(0, pos);
            g_uart3_cmd_buf.erase(0, pos + 1);
            // 去除空白字符
            while (!cmd.empty() && (cmd.back() == '\r' || cmd.back() == '\n' || cmd.back() == ' '))
                cmd.pop_back();
            while (!cmd.empty() && (cmd.front() == '\r' || cmd.front() == '\n' || cmd.front() == ' '))
                cmd.erase(0, 1);
            if (cmd.empty()) continue;

            cout << "\r[串口3] " << cmd << "\n> " << flush;

            if (g_armCtrl && g_armCtrl->getControlMode() == ArmController::MODE_FACE_TRACKING) {
                vector<string> tokens;
                stringstream ss(cmd);
                string token;
                while (getline(ss, token, ',')) {
                    tokens.push_back(token);
                }
                if (tokens.empty()) continue;
                if (tokens.size() % 2 != 0) {
                    cout << "[人脸追踪] 指令格式错误（需成对出现）: " << cmd << endl;
                    continue;
                }
                bool any_moved = false;
                for (size_t i = 0; i < tokens.size(); i += 2) {
                    string dir = tokens[i];
                    double angle;
                    try {
                        angle = stod(tokens[i+1]);
                    } catch (...) {
                        cout << "[人脸追踪] 角度解析失败: " << tokens[i+1] << endl;
                        continue;
                    }
                    if (fabs(angle) < 0.01) continue;
                    bool moved = false;
                    // 左右取反：l 执行右转，r 执行左转；上下不变
                    if (dir == "l") {
                        moved = g_armCtrl->faceTrackingMoveRight(angle);
                    } else if (dir == "r") {
                        moved = g_armCtrl->faceTrackingMoveLeft(angle);
                    } else if (dir == "u") {
                        moved = g_armCtrl->faceTrackingMoveUp(angle);
                    } else if (dir == "d") {
                        moved = g_armCtrl->faceTrackingMoveDown(angle);
                    } else {
                        cout << "[人脸追踪] 未知方向: " << dir << endl;
                        continue;
                    }
                    if (moved) {
                        any_moved = true;
                        cout << "[人脸追踪] 执行 " << dir << " " << angle << "°" << endl;
                    } else {
                        cout << "[人脸追踪] 移动失败 " << dir << " " << angle << "° (可能超出限位或无解)" << endl;
                    }
                }
                if (any_moved) {
                    string aCmd = g_armCtrl->buildACommand(200);
                    if (g_uart2_ptr) send_command(g_uart2_ptr, aCmd);
                    g_armCtrl->resetFaceTrackingTimer();
                }
            } else {
                cout << "[人脸追踪] 未处于人脸追踪模式，忽略命令" << endl;
            }
        }
    }
}

// ==================== UDP 回调 ====================
void onUdpRecv(const uint8_t* data, size_t size, const string& ip, uint16_t port) {
    string msg(reinterpret_cast<const char*>(data), size);
    if (msg.empty()) return;

    bool should_print = true;
    if (g_armCtrl && g_armCtrl->getControlMode() == ArmController::MODE_FACE_TRACKING) {
        should_print = false;
    }

    {
        lock_guard<mutex> lock(g_remote_mutex);
        g_remote_ip = ip;
        g_remote_port = port;
    }

    udp_queue.push(msg);
    if (should_print) {
        cout << "[UDP] 收到 " << msg << " 来自 " << ip << ":" << port << endl;
    }
}

// ==================== 协议解析 ====================
bool parseJoystickMsg(const string& msg, int& lx, int& ly, int& rx, int& ry,
                      double& s1, double& s2) {
    if (msg.substr(0,2) != "J,") return false;
    stringstream ss(msg.substr(2));
    char comma;
    ss >> lx >> comma >> ly >> comma >> rx >> comma >> ry >> comma >> s1 >> comma >> s2;
    return !ss.fail();
}

bool parseMoveMsg(const string& msg, double& x, double& y, double& z, double& att,
                  double& a5, double& a6, int& timeMs) {
    if (msg.substr(0,2) != "M,") return false;
    stringstream ss(msg.substr(2));
    char comma;
    ss >> x >> comma >> y >> comma >> z >> comma >> att >> comma >> a5 >> comma >> a6 >> comma >> timeMs;
    return !ss.fail();
}

// ==================== 发送实际状态 ====================
void sendStatusToRemote() {
    string ip;
    uint16_t port;
    {
        lock_guard<mutex> lock(g_remote_mutex);
#ifdef REMOTE_IP
        if (REMOTE_IP[0] != '\0') {
            ip = REMOTE_IP;
            port = TARGET_UDP_PORT;
        } else
#endif
        {
            if (g_remote_ip.empty()) return;
            ip = g_remote_ip;
            port = g_remote_port;
        }
    }

    array<double,6> angles;
    {
        lock_guard<mutex> lock(g_servo_mutex);
        angles = g_servo_angles;
    }

    char buf[128];
    snprintf(buf, sizeof(buf), "S,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f",
             angles[0], angles[1], angles[2], angles[3], angles[4], angles[5]);
    string status = buf;

    if (g_udp) {
        g_udp->send(status, ip, port);
        if (!g_armCtrl || g_armCtrl->getControlMode() != ArmController::MODE_FACE_TRACKING) {
            cout << "[状态] 已发送: " << status << " -> " << ip << ":" << port << endl;
        }
    }
}

// ==================== 发送虚拟状态 ====================
void sendVirtualStatus(const ArmState& state) {
    string ip;
    uint16_t port;
    {
        lock_guard<mutex> lock(g_remote_mutex);
#ifdef REMOTE_IP
        if (REMOTE_IP[0] != '\0') {
            ip = REMOTE_IP;
            port = TARGET_UDP_PORT;
        } else
#endif
        {
            if (g_remote_ip.empty()) return;
            ip = g_remote_ip;
            port = g_remote_port;
        }
    }

    char buf[160];
    snprintf(buf, sizeof(buf), "VS,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f",
             state.t1, state.t2, state.t3, state.t4, state.angle5, state.angle6, state.z);
    string vsMsg = buf;

    if (g_udp) {
        g_udp->send(vsMsg, ip, port);
        if (!g_armCtrl || g_armCtrl->getControlMode() != ArmController::MODE_FACE_TRACKING) {
            cout << "[虚拟] 已发送: " << vsMsg << " -> " << ip << ":" << port << endl;
        }
    }
}

// ==================== 帮助信息 ====================
void printHelp() {
    cout << "\n========== 机械臂控制程序 ==========" << endl;
    cout << "UDP端口: " << LOCAL_UDP_PORT << " 回复端口: " << TARGET_UDP_PORT << endl;
    cout << "摇杆模式: J,lx,ly,rx,ry,s1,s2" << endl;
    cout << "坐标模式: M,x,y,z,att,a5,a6,time" << endl;
    cout << "人脸追踪模式: MODE,2  串口3指令格式: r,3,u,8# (方向:l/r/u/d, 角度)" << endl;
    cout << "           注意：左右指令已交换（l->右转，r->左转），上下指令不变" << endl;
    cout << "急停: STOP  退出: exit" << endl;
    cout << "====================================" << endl;
}

// ==================== 主函数 ====================
int main() {
    UartController uart2("/dev/ttymxc1");
    if (!uart2.isOpen()) {
        cerr << "错误：无法打开串口2 /dev/ttymxc1" << endl;
        return 1;
    }
    cout << "[INFO] 串口2已打开（舵机控制器）" << endl;
    g_uart2_ptr = &uart2;

    UartController uart3("/dev/ttymxc2");
    if (!uart3.isOpen()) {
        cerr << "警告：串口3未打开，将仅使用串口2" << endl;
    } else {
        cout << "[INFO] 串口3已打开（人脸追踪指令输入）" << endl;
    }

    UartManager manager;
    manager.addUart(&uart2, onReceive);
    if (uart3.isOpen()) manager.addUart(&uart3, onReceive);

    UdpSocket udp;
    if (!udp.bind(LOCAL_UDP_PORT)) {
        cerr << "UDP 绑定端口 " << LOCAL_UDP_PORT << " 失败" << endl;
        return 1;
    }
    udp.setReceiveCallback(onUdpRecv);
    udp.startReceive();
    g_udp = &udp;

    ArmController armCtrl;
    g_armCtrl = &armCtrl;
    printHelp();

    auto last_update = chrono::steady_clock::now();
    auto last_vs_sent = chrono::steady_clock::now();
    auto last_query_sent = chrono::steady_clock::now();

    const auto UPDATE_INTERVAL = chrono::milliseconds(20);
    const auto VS_INTERVAL     = chrono::milliseconds(100);
    const auto QUERY_INTERVAL  = chrono::milliseconds(250);

    while (!exit_flag) {
        auto now = chrono::steady_clock::now();

        string msg;
        while (udp_queue.tryPop(msg)) {
            if (armCtrl.getControlMode() == ArmController::MODE_FACE_TRACKING) {
                if (msg != "STOP" && msg.substr(0,4) != "MODE") {
                    continue;
                }
            }

            if (msg == "STOP") {
                send_command(&uart2, "#PALL");
                armCtrl.emergencyStop();
                if (armCtrl.getControlMode() != ArmController::MODE_FACE_TRACKING) {
                    cout << "[CTRL] 急停！" << endl;
                }
            } else if (msg.substr(0,2) == "J,") {
                int lx, ly, rx, ry;
                double s1, s2;
                if (parseJoystickMsg(msg, lx, ly, rx, ry, s1, s2)) {
                    armCtrl.setJoystick(lx, ly, rx, ry, s1, s2);
                    armCtrl.setMode(true);
                    if (armCtrl.getControlMode() != ArmController::MODE_JOYSTICK) {
                        armCtrl.setControlMode(ArmController::MODE_JOYSTICK);
                        if (armCtrl.getControlMode() != ArmController::MODE_FACE_TRACKING) {
                            cout << "[CTRL] 切换至摇杆模式" << endl;
                        }
                    }
                } else {
                    cerr << "[ERR] 摇杆消息解析错误: " << msg << endl;
                }
            } else if (msg.substr(0,2) == "M,") {
                double x, y, z, att, a5, a6;
                int timeMs;
                if (parseMoveMsg(msg, x, y, z, att, a5, a6, timeMs)) {
                    string cmd;
                    if (armCtrl.executeMove(x, y, z, att, a5, a6, timeMs, cmd)) {
                        send_command(&uart2, cmd);
                    }
                    if (armCtrl.getControlMode() != ArmController::MODE_COORD) {
                        armCtrl.setControlMode(ArmController::MODE_COORD);
                        if (armCtrl.getControlMode() != ArmController::MODE_FACE_TRACKING) {
                            cout << "[CTRL] 切换至坐标模式" << endl;
                        }
                    }
                } else {
                    cerr << "[ERR] 坐标消息解析错误: " << msg << endl;
                }
            } else if (msg == "MODE,0") {
                armCtrl.setControlMode(ArmController::MODE_JOYSTICK);
                armCtrl.setMode(true);
                if (armCtrl.getControlMode() != ArmController::MODE_FACE_TRACKING) {
                    cout << "[CTRL] 切换至摇杆模式" << endl;
                }
            } else if (msg == "MODE,1") {
                armCtrl.setControlMode(ArmController::MODE_COORD);
                armCtrl.setMode(false);
                if (armCtrl.getControlMode() != ArmController::MODE_FACE_TRACKING) {
                    cout << "[CTRL] 切换至坐标模式" << endl;
                }
            } else if (msg == "MODE,2") {
                armCtrl.setControlMode(ArmController::MODE_FACE_TRACKING);
                cout << "[CTRL] 切换至人脸追踪模式" << endl;
            } else {
                if (armCtrl.getControlMode() != ArmController::MODE_FACE_TRACKING) {
                    cerr << "[WARN] 未知 UDP 消息: " << msg << endl;
                }
            }
        }

        if (armCtrl.getControlMode() == ArmController::MODE_JOYSTICK && armCtrl.isJoystickMode()) {
            auto elapsed = chrono::duration_cast<chrono::duration<double>>(now - last_update);
            if (elapsed >= UPDATE_INTERVAL) {
                last_update = now;
                string cmd;
                if (armCtrl.update(elapsed.count(), cmd)) {
                    send_command(&uart2, cmd);
                }
            }
        }

        if (chrono::duration_cast<chrono::milliseconds>(now - last_vs_sent) >= VS_INTERVAL) {
            ArmState currentState = armCtrl.getState();
            sendVirtualStatus(currentState);
            last_vs_sent = now;
        }

        if (!g_query_pending &&
            chrono::duration_cast<chrono::milliseconds>(now - last_query_sent) >= QUERY_INTERVAL) {
            send_command(&uart2, "#QALL");
            g_query_pending = true;
            g_query_sent_time = now;
            g_servo_reply_ready = false;
            last_query_sent = now;
        }

        if (g_query_pending) {
            bool timed_out = (chrono::duration_cast<chrono::milliseconds>(now - g_query_sent_time) > chrono::milliseconds(200));
            if (g_servo_reply_ready || timed_out) {
                if (g_servo_reply_ready) {
                    sendStatusToRemote();
                }
                g_query_pending = false;
                g_servo_reply_ready = false;
            }
        }

        manager.poll(10);

        if (armCtrl.getControlMode() == ArmController::MODE_FACE_TRACKING) {
            string returnCmd;
            if (armCtrl.checkAndReturnToInit(returnCmd)) {
                send_command(&uart2, returnCmd);
            }
        }

        fd_set stdin_fds;
        FD_ZERO(&stdin_fds);
        FD_SET(STDIN_FILENO, &stdin_fds);
        struct timeval tv = {0, 0};
        if (select(STDIN_FILENO + 1, &stdin_fds, NULL, NULL, &tv) > 0) {
            string line;
            getline(cin, line);
            if (line.empty()) continue;
            istringstream iss(line);
            string cmd;
            iss >> cmd;

            if (cmd == "exit") {
                exit_flag = true;
            } else if (cmd == "move") {
                double x, y, z, att, a5, a6;
                int t;
                if (iss >> x >> y >> z >> att >> a5 >> a6 >> t) {
                    string cmd_str = generate_move_command(x, y, z, att, a5, a6, t);
                    if (!cmd_str.empty()) send_command(&uart2, cmd_str);
                } else {
                    cerr << "用法: move <x> <y> <z> <att> <a5> <a6> <t>" << endl;
                }
            } else if (cmd == "stop") {
                int idx;
                if (iss >> idx) send_command(&uart2, generate_stop_command(idx));
                else cerr << "用法: stop <index>" << endl;
            } else if (cmd == "stopall") {
                send_command(&uart2, generate_stopall_command());
            } else if (cmd == "query") {
                int idx;
                if (iss >> idx) send_command(&uart2, generate_query_command(idx));
                else cerr << "用法: query <index>" << endl;
            } else if (cmd == "queryall") {
                send_command(&uart2, generate_queryall_command());
            } else if (cmd == "help") {
                printHelp();
            } else if (cmd == "grip_rot") {
                double ang; int t;
                if (iss >> ang >> t) send_command(&uart2, generate_gripper_rotate_command(ang, t));
                else cerr << "用法: grip_rot <angle> <time_ms>" << endl;
            } else if (cmd == "grip_close") {
                double ang; int t;
                if (iss >> ang >> t) send_command(&uart2, generate_gripper_close_command(ang, t));
                else cerr << "用法: grip_close <angle> <time_ms>" << endl;
            } else {
                cerr << "未知命令，输入 help 查看帮助" << endl;
            }
        }
    }

    udp.stopReceive();
    cout << "[INFO] 程序退出" << endl;
    return 0;
}