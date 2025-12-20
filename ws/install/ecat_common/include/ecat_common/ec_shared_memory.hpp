#pragma once
#include <atomic>

constexpr int MAX_JOINTS = 16;

struct SharedMemory
{
    std::atomic<double> state_pos[MAX_JOINTS];
    std::atomic<double> state_vel[MAX_JOINTS];
    std::atomic<double> state_tau[MAX_JOINTS];

    std::atomic<double> cmd_pos[MAX_JOINTS];
    std::atomic<double> cmd_vel[MAX_JOINTS];
    std::atomic<double> cmd_tau[MAX_JOINTS];
};