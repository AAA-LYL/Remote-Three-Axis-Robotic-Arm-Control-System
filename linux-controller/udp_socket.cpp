#include "udp_socket.h"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <cerrno>
#include <iostream>

UdpSocket::UdpSocket()
        : sockfd_(-1), callback_(nullptr), running_(false) {
    pthread_mutex_init(&mutex_, nullptr);
}

UdpSocket::~UdpSocket() {
    stopReceive();
    closeSocket();
    pthread_mutex_destroy(&mutex_);
}

// ---------- 绑定 ----------
bool UdpSocket::bind(uint16_t port) {
    return bind("0.0.0.0", port);
}

bool UdpSocket::bind(const std::string& ip, uint16_t port) {
    closeSocket();                     // 关闭旧套接字
    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd_ < 0) {
        std::cerr << "socket() failed: " << std::strerror(errno) << std::endl;
        return false;
    }

    // 设置 1 秒接收超时，保证线程可退出
    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    if (setsockopt(sockfd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
        std::cerr << "setsockopt(SO_RCVTIMEO) failed: " << std::strerror(errno) << std::endl;
        closeSocket();
        return false;
    }

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) <= 0) {
        std::cerr << "Invalid IP: " << ip << std::endl;
        closeSocket();
        return false;
    }

    if (::bind(sockfd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::cerr << "bind() failed: " << std::strerror(errno) << std::endl;
        closeSocket();
        return false;
    }
    return true;
}

// ---------- 回调设置 ----------
void UdpSocket::setReceiveCallback(ReceiveCallback cb) {
    callback_ = cb;
}

// ---------- 发送 ----------
bool UdpSocket::send(const uint8_t* data, size_t size,
                     const std::string& ip, uint16_t port) {
    if (sockfd_ < 0) return false;

    struct sockaddr_in dest;
    std::memset(&dest, 0, sizeof(dest));
    dest.sin_family = AF_INET;
    dest.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &dest.sin_addr) <= 0) {
        std::cerr << "Invalid destination IP: " << ip << std::endl;
        return false;
    }

    ssize_t sent = sendto(sockfd_, data, size, 0,
                          reinterpret_cast<struct sockaddr*>(&dest), sizeof(dest));
    if (sent < 0) {
        std::cerr << "sendto() failed: " << std::strerror(errno) << std::endl;
        return false;
    }
    return static_cast<size_t>(sent) == size;
}

bool UdpSocket::send(const std::string& data,
                     const std::string& ip, uint16_t port) {
    return send(reinterpret_cast<const uint8_t*>(data.data()),
                data.size(), ip, port);
}

// ---------- 线程管理 ----------
void UdpSocket::startReceive() {
    if (sockfd_ < 0) {
        std::cerr << "Socket not bound, cannot start receive" << std::endl;
        return;
    }
    pthread_mutex_lock(&mutex_);
    if (running_) {
        pthread_mutex_unlock(&mutex_);
        return;                     // 已经在运行
    }
    running_ = true;
    pthread_mutex_unlock(&mutex_);

    // 创建线程，传递 this 指针作为参数
    if (pthread_create(&thread_, nullptr, recvThreadFunc, this) != 0) {
        std::cerr << "pthread_create failed" << std::endl;
        pthread_mutex_lock(&mutex_);
        running_ = false;
        pthread_mutex_unlock(&mutex_);
    }
}

void UdpSocket::stopReceive() {
    // 安全地停止线程
    pthread_mutex_lock(&mutex_);
    if (!running_) {
        pthread_mutex_unlock(&mutex_);
        return;
    }
    running_ = false;
    pthread_mutex_unlock(&mutex_);

    // 等待线程退出（recvfrom 会在最多 1 秒内超时并检查标志）
    pthread_join(thread_, nullptr);
}

// ---------- 静态线程入口 ----------
void* UdpSocket::recvThreadFunc(void* arg) {
    UdpSocket* self = static_cast<UdpSocket*>(arg);
    self->recvLoop();
    return nullptr;
}

// ---------- 接收主循环（在子线程中运行） ----------
void UdpSocket::recvLoop() {
    while (true) {
        // 检查是否需要退出（受互斥锁保护）
        pthread_mutex_lock(&mutex_);
        bool should_run = running_;
        pthread_mutex_unlock(&mutex_);
        if (!should_run) break;

        uint8_t buffer[65536];
        struct sockaddr_in from;
        socklen_t fromlen = sizeof(from);

        ssize_t n = recvfrom(sockfd_, buffer, sizeof(buffer), 0,
                             reinterpret_cast<struct sockaddr*>(&from), &fromlen);
        if (n > 0) {
            if (callback_) {
                char ip_str[INET_ADDRSTRLEN];
                inet_ntop(AF_INET, &from.sin_addr, ip_str, sizeof(ip_str));
                callback_(buffer, static_cast<size_t>(n),
                          std::string(ip_str), ntohs(from.sin_port));
            }
        } else if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                // 超时，继续循环（会再次检查 running_）
                continue;
            } else {
                // 其他错误（如套接字关闭），退出循环
                std::cerr << "recvfrom error: " << std::strerror(errno) << std::endl;
                break;
            }
        }
    }
}

// ---------- 关闭套接字 ----------
void UdpSocket::closeSocket() {
    if (sockfd_ != -1) {
        close(sockfd_);
        sockfd_ = -1;
    }
}