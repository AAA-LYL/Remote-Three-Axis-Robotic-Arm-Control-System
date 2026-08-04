/**
 * @file uart_manager.h
 * @brief 串口管理器：管理多个串口，提供非阻塞轮询接收
 */

#ifndef UART_MANAGER_H
#define UART_MANAGER_H

#include <vector>
#include "uart_controller.h"

/// 串口数据接收回调函数类型
typedef void (*UartCallback)(UartController* uart, const char* data, int len);
///定义回调函数指针
class UartManager {
public:
    ~UartManager();

    /**
     * @brief 添加串口到管理器，并注册回调
     * @param uart     串口控制器指针（外部保证生命周期）
     * @param callback 数据到达时的回调函数
     */
    void addUart(UartController* uart, UartCallback callback);

    /**
     * @brief 从管理器中移除串口
     * @param uart 串口控制器指针
     */
    void removeUart(UartController* uart);

    /**
     * @brief 非阻塞轮询所有串口，读取数据并调用回调
     * @param timeoutMs select 超时毫秒（默认 100ms）
     * @return 处理的串口数据包数量
     */
    int poll(int timeoutMs = 100);

private:
    struct Item {
        UartController* uart;
        UartCallback callback;
    };
    std::vector<Item> items_;
};

#endif // UART_MANAGER_H