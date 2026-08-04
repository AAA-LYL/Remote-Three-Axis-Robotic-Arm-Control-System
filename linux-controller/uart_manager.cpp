/**
 * @file uart_manager.cpp
 * @brief 串口管理器实现（单线程轮询版）
 */

#include "uart_manager.h"
#include <sys/select.h>
#include <unistd.h>
#include <algorithm>
#include <iostream>
#include <cstring>
#include <cerrno>

UartManager::~UartManager() {
    // 无动态资源，无需额外清理
}
//ttySAC 1
void UartManager::addUart(UartController* uart, UartCallback callback) {
    if (!uart) {
        std::cerr << "[ERROR] addUart: uart 指针为空" << std::endl;
        return;
    }
    if (!uart->isOpen()) {
        std::cerr << "[WARN] 串口 " << uart->getDevice() << " 未打开，无法添加" << std::endl;
        return;
    }
    for (const auto& item : items_) {
        if (item.uart == uart) {
            std::cerr << "[WARN] 串口 " << uart->getDevice() << " 已存在" << std::endl;
            return;
        }
    }
    items_.push_back({uart, callback});
    //std::cout << "[INFO] 添加串口 " << uart->getDevice() << " 到管理器" << std::endl;
}

void UartManager::removeUart(UartController* uart) {
    auto it = std::remove_if(items_.begin(), items_.end(),
                             [uart](const Item& item) { return item.uart == uart; });
    if (it != items_.end()) {
        items_.erase(it, items_.end());
        std::cout << "[INFO] 移除串口 " << uart->getDevice() << std::endl;
    } else {
        std::cerr << "[WARN] 尝试移除不存在的串口" << std::endl;
    }
}

int UartManager::poll(int timeoutMs) {
    if (items_.empty()) return 0;

    fd_set read_fds;
    int max_fd = 0;
    FD_ZERO(&read_fds);
    for (const auto& item : items_) {
        int fd = item.uart->getFd();
        if (fd >= 0) {
            FD_SET(fd, &read_fds);
            if (fd > max_fd) max_fd = fd;
        }
    }
    if (max_fd == 0) return 0;

    struct timeval tv;
    tv.tv_sec = timeoutMs / 1000;
    tv.tv_usec = (timeoutMs % 1000) * 1000;

    int ret = select(max_fd + 1, &read_fds, NULL, NULL, &tv);
    if (ret <= 0) return 0;   // 无数据或错误

    int processed = 0;
    char buffer[256];
    for (const auto& item : items_) {
        int fd = item.uart->getFd();
        if (FD_ISSET(fd, &read_fds)) {
            int n = item.uart->readNonBlock(buffer, sizeof(buffer) - 1);
            if (n > 0) {
                buffer[n] = '\0';
                if (item.callback) {
                    item.callback(item.uart, buffer, n);
                    ++processed;
                } else {
                    std::cerr << "[WARN] 串口 " << item.uart->getDevice() << " 未注册回调" << std::endl;
                }
            } else if (n < 0) {
                std::cerr << "[ERROR] 读取串口 " << item.uart->getDevice() << " 数据失败" << std::endl;
            }
        }
    }
    return processed;
}