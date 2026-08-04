/**
 * @file msg_queue.h
 * @brief 线程安全的消息队列模板（Header-Only）
 */

#ifndef MSG_QUEUE_H
#define MSG_QUEUE_H

#include <queue>
#include <mutex>
#include <condition_variable>

/**
 * @brief 线程安全队列，支持阻塞/非阻塞 pop
 * @tparam T 存储的消息类型
 */
template<typename T>
class MsgQueue {
public:
    /**
     * @brief 向队列尾部添加消息，并通知等待线程
     * @param msg 消息对象
     */
    void push(const T& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.push(msg);
        cond_.notify_one();
    }

    /**
     * @brief 尝试非阻塞地取出队首消息
     * @param msg 输出参数，存放取出的消息
     * @return 如果队列非空且取出成功返回 true，否则 false
     */
    bool tryPop(T& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) return false;
        msg = queue_.front();
        queue_.pop();
        return true;
    }

    /**
     * @brief 阻塞等待并取出队首消息
     * @param msg 输出参数，存放取出的消息
     */
    void waitAndPop(T& msg) {
        std::unique_lock<std::mutex> lock(mutex_);
        cond_.wait(lock, [this] { return !queue_.empty(); });
        msg = queue_.front();
        queue_.pop();
    }

    /**
     * @brief 判断队列是否为空
     */
    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }

private:
    std::queue<T> queue_;               ///< 底层容器
    mutable std::mutex mutex_;          ///< 互斥锁
    std::condition_variable cond_;      ///< 条件变量，用于阻塞等待
};

#endif // MSG_QUEUE_H