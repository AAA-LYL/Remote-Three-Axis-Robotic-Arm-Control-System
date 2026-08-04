/**
 * @file uart_controller.cpp
 * @brief 串口控制器类实现
 */

#include "uart_controller.h"
#include <fcntl.h>      // open, fcntl
#include <unistd.h>     // read, write, close
#include <termios.h>    // termios 结构体
#include <sys/select.h> // select
#include <cstring>      // memset, strerror
#include <cerrno>       // errno
#include <iostream>     // 调试输出

UartController::UartController(const std::string& device, int baudrate)
        : fd_(-1), device_(device)
{
    fd_ = open(device_.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ < 0) {
        std::cerr << "[ERROR] 打开串口 " << device_ << " 失败: " << strerror(errno) << std::endl;
        return;
    }
    if (!configureTermios(baudrate)) {
        std::cerr << "[ERROR] 配置串口 " << device_ << " 失败" << std::endl;
        close(fd_);
        fd_ = -1;
    }
}

UartController::~UartController() {
    if (fd_ >= 0) {
        close(fd_);
        std::cout << "[INFO] 串口 " << device_ << " 已关闭" << std::endl;
    }
}

bool UartController::configureTermios(int baudrate) {
    struct termios tty;
    if (tcgetattr(fd_, &tty) != 0) {
        std::cerr << "[ERROR] tcgetattr 失败: " << strerror(errno) << std::endl;
        return false;
    }

    speed_t speed;
    switch (baudrate) {
        case 9600:   speed = B9600; break;
        case 19200:  speed = B19200; break;
        case 38400:  speed = B38400; break;
        case 57600:  speed = B57600; break;
        case 115200: speed = B115200; break;
        default:     speed = B115200;
    }
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    // 控制模式：8N1，无流控
    tty.c_cflag |= CLOCAL | CREAD;      // 忽略 modem 控制线，启用接收
    tty.c_cflag &= ~CSIZE;              // 清除数据位掩码
    tty.c_cflag |= CS8;                 // 8 数据位
    tty.c_cflag &= ~PARENB;             // 无奇偶校验
    tty.c_cflag &= ~CSTOPB;             // 1 停止位
    tty.c_cflag &= ~CRTSCTS;            // 关闭硬件流控

    // 输入模式：原始数据，关闭软件流控
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_iflag &= ~(INLCR | ICRNL | IGNCR);  // 不转换换行符

    // 本地模式：原始输入，无回显，无信号处理
    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);

    // 输出模式：原始输出
    tty.c_oflag &= ~OPOST;

    // 超时设置：VMIN=0（无最小字符），VTIME=1（100ms）
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        std::cerr << "[ERROR] tcsetattr 失败: " << strerror(errno) << std::endl;
        return false;
    }
    return true;
}

bool UartController::sendRaw(const std::string& data) {
    if (fd_ < 0) {
        std::cerr << "[ERROR] 串口未打开，无法发送" << std::endl;
        return false;
    }
    ssize_t len = write(fd_, data.c_str(), data.size());
    if (len < 0) {
        std::cerr << "[ERROR] 写入串口失败: " << strerror(errno) << std::endl;
        return false;
    }
    if ((size_t)len != data.size()) {
        std::cerr << "[WARN] 仅发送了 " << len << "/" << data.size() << " 字节" << std::endl;
    }
    return true;
}

int UartController::receive(char* buffer, int size, int timeoutMs) {
    if (fd_ < 0) {
        std::cerr << "[ERROR] 串口未打开，无法接收" << std::endl;
        return -1;
    }
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(fd_, &fds);
    struct timeval tv;
    tv.tv_sec = timeoutMs / 1000;
    tv.tv_usec = (timeoutMs % 1000) * 1000;
    int ret = select(fd_ + 1, &fds, NULL, NULL, &tv);
    if (ret < 0) {
        std::cerr << "[ERROR] select 失败: " << strerror(errno) << std::endl;
        return -1;
    } else if (ret == 0) {
        return 0;   // 超时
    }
    ret = read(fd_, buffer, size - 1);
    if (ret < 0) {
        std::cerr << "[ERROR] read 失败: " << strerror(errno) << std::endl;
        return -1;
    }
    buffer[ret] = '\0';
    return ret;
}

int UartController::readNonBlock(char* buffer, int size) {
    if (fd_ < 0) return -1;
    int ret = read(fd_, buffer, size);
    if (ret < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        std::cerr << "[ERROR] readNonBlock 失败: " << strerror(errno) << std::endl;
    }
    return ret;
}