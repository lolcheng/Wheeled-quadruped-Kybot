#pragma once

#include <atomic>

class SpinLock {
private:
    std::atomic_flag flag = ATOMIC_FLAG_INIT;

public:
    void lock() {
        // 循环尝试设置标志，直到成功获取锁
        while (flag.test_and_set(std::memory_order_acquire)) {
            
        }
    }

    void unlock() {
        // 释放锁，清除标志
        flag.clear(std::memory_order_release);
    }
};