/**
 * @file uart_controller.h
 * @brief 串口控制器类声明，封装 Linux 串口基础操作
 */

#ifndef UART_CONTROLLER_H
#define UART_CONTROLLER_H

#include <string>

class UartController {
public:
    /**
     * @brief 构造函数，自动打开并配置串口
     * @param device   设备路径，如 "/dev/ttymxc1"
     * @param baudrate 波特率，默认115200
     */
    UartController(const std::string& device, int baudrate = 115200);
    ~UartController();

    /// 检查串口是否成功打开
    bool isOpen() const { return fd_ >= 0; }
    /// 获取文件描述符，用于 select/poll
    int getFd() const { return fd_; }
    /// 获取设备路径
    std::string getDevice() const { return device_; }

    /**
     * @brief 发送原始数据（不会自动添加换行符）
     * @param data 要发送的字符串
     * @return true 发送成功，false 失败
     */
    bool sendRaw(const std::string& data);

    /**
     * @brief 阻塞接收数据（带超时）
     * @param buffer    接收缓冲区
     * @param size      缓冲区大小
     * @param timeoutMs 超时毫秒数
     * @return 实际读取字节数，0=超时无数据，-1=错误
     */
    int receive(char* buffer, int size, int timeoutMs);

    /**
     * @brief 非阻塞读取（用于 select 循环）
     * @param buffer 接收缓冲区
     * @param size   缓冲区大小
     * @return 实际读取字节数，0=无数据，-1=错误
     */
    int readNonBlock(char* buffer, int size);

private:
    int fd_;                ///< 串口文件描述符
    std::string device_;    ///< 设备路径

    /**
     * @brief 配置串口属性（115200 8N1，无流控，原始模式）
     * @param baudrate 波特率
     * @return true 配置成功，false 失败
     */
    bool configureTermios(int baudrate);
};

#endif // UART_CONTROLLER_H