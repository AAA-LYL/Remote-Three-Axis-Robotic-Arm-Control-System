#ifndef UDP_SOCKET_H
#define UDP_SOCKET_H

#include <cstdint>
#include <string>

class UdpSocket {
public:
    // 接收回调函数类型：数据指针、长度、发送方IP、发送方端口
    using ReceiveCallback = void (*)(const uint8_t* data, size_t size,
                                     const std::string& sender_ip, uint16_t sender_port);

    UdpSocket();
    ~UdpSocket();

    // 禁止拷贝（套接字独占）
    UdpSocket(const UdpSocket&) = delete;
    UdpSocket& operator=(const UdpSocket&) = delete;

    // 绑定本地地址和端口
    bool bind(uint16_t port);
    bool bind(const std::string& ip, uint16_t port);

    // 设置接收回调函数（必须在 startReceive() 之前调用）
    void setReceiveCallback(ReceiveCallback cb);

    // 发送数据
    bool send(const uint8_t* data, size_t size, const std::string& ip, uint16_t port);
    bool send(const std::string& data, const std::string& ip, uint16_t port);

    // 启动/停止接收线程
    void startReceive();
    void stopReceive();

private:
    int sockfd_;                       // 套接字文件描述符，-1 表示无效
    ReceiveCallback callback_;         // 用户回调

    // pthread 线程相关
    pthread_t thread_;                 // 线程句柄
    bool running_;                     // 线程运行标志（受互斥锁保护）
    pthread_mutex_t mutex_;            // 保护 running_ 的互斥锁

    // 接收线程主循环（作为静态函数，再通过 this 调用成员版本）
    static void* recvThreadFunc(void* arg);
    void recvLoop();

    // 安全关闭套接字
    void closeSocket();
};

#endif // UDP_SOCKET_H