#pragma once
#include <atomic>

struct imu_shm {
    std::atomic<double> qx;
    std::atomic<double> qy;
    std::atomic<double> qz;
    std::atomic<double> qw;

    std::atomic<double> wx;
    std::atomic<double> wy;
    std::atomic<double> wz;

    std::atomic<double> ax;
    std::atomic<double> ay;
    std::atomic<double> az;
};

typedef struct imu_shm imu_shm_t;