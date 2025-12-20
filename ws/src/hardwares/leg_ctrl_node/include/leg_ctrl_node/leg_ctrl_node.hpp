#pragma once

#include "rclcpp/rclcpp.hpp"
#include "ecat_common/ec_shared_memory.hpp"
// #include "wquad_msgs/msg/teleoperate.hpp" // joytick test
#include "ismc_ecat.h"
#include <atomic>

class LegCtrlNode : public rclcpp::Node {
public:
    LegCtrlNode();
    ~LegCtrlNode();
private:
    void front_leg_ctrl_loop(void);
    void back_leg_ctrl_loop(void);
    void sync_timer_loop(void);
    void cmd_update_loop(void);
    // void wquad_teleop_callback(const wquad_msgs::msg::Teleoperate msg); // joytick test
    std::thread _front_leg_ctrl_thread;
    std::thread _back_leg_ctrl_thread;
    std::thread _cmd_update_thread;
    std::thread _sync_timer_loop;
    ecat_mng_t _ecat1;
    ecat_mng_t _ecat2;

    ismc_ctrl_t *ecat1_ctrl_buf[2];
    ismc_status_t *ecat1_status_buf[2];
    ismc_ctrl_t *ecat2_ctrl_buf[2];
    ismc_status_t *ecat2_status_buf[2];
    SharedMemory *_shm;

    struct wquad_odom odom;

    bool act_stand_up;
    bool act_squat_dn;


    std::atomic<int> ctrl_idx{0};
    std::atomic<int> status_idx{0};
    std::atomic<bool> _ready{false};

    std::condition_variable _cv;
    std::mutex _cv_mtx;

    // rclcpp::Subscription<wquad_msgs::msg::Teleoperate>::SharedPtr teleop_sub_; // joytick test
};

