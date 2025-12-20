
#include "leg_ctrl_node.hpp"
#include <thread>
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>

static int bind_thread_to_core(std::thread &th, int core_id) {
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(core_id, &cpuset);
    int rc = pthread_setaffinity_np(th.native_handle(), sizeof(cpu_set_t), &cpuset);
    return rc;
}


LegCtrlNode::LegCtrlNode() : rclcpp::Node("leg_ctrl_node") {

    _ecat1.master_idx = 1;
    _ecat1.slave_num = 8;
    _ecat1.master = nullptr;
    _ecat1.domain = nullptr;
    _ecat1.domain_pd = nullptr;
    _ecat1.entry_regs = nullptr;
    _ecat1.pdo_entries = nullptr;
    _ecat1._data = {nullptr, nullptr};
    ecat1_ctrl_buf[0] = new ismc_ctrl_t[_ecat1.slave_num + _ecat2.slave_num]();
    ecat1_ctrl_buf[1] = new ismc_ctrl_t[_ecat1.slave_num + _ecat2.slave_num]();
    ecat1_status_buf[0] = new ismc_status_t[_ecat1.slave_num + _ecat2.slave_num]();
    ecat1_status_buf[1] = new ismc_status_t[_ecat1.slave_num + _ecat2.slave_num]();
    if (ecat1_ctrl_buf[0] == nullptr || ecat1_ctrl_buf[1] == nullptr || \
        ecat1_status_buf[0] == nullptr || ecat1_status_buf[1] == nullptr) {
        RCLCPP_INFO(this->get_logger(), "EtherCAT0 config failed: no data memery");
    } else {
        RCLCPP_INFO(this->get_logger(), "EtherCAT0 config successfully");
    }

    _ecat2.master_idx = 2;
    _ecat2.slave_num = 8;
    _ecat2.master = nullptr;
    _ecat2.domain = nullptr;
    _ecat2.domain_pd = nullptr;
    _ecat2.entry_regs = nullptr;
    _ecat2.pdo_entries = nullptr;
    _ecat2._data = {nullptr, nullptr};
    ecat2_ctrl_buf[0] = new ismc_ctrl_t[_ecat2.slave_num + _ecat2.slave_num]();
    ecat2_ctrl_buf[1] = new ismc_ctrl_t[_ecat2.slave_num + _ecat2.slave_num]();
    ecat2_status_buf[0] = new ismc_status_t[_ecat2.slave_num + _ecat2.slave_num]();
    ecat2_status_buf[1] = new ismc_status_t[_ecat2.slave_num + _ecat2.slave_num]();
    if (ecat2_ctrl_buf[0] == nullptr || ecat2_ctrl_buf[1] == nullptr || \
        ecat2_status_buf[0] == nullptr || ecat2_status_buf[1] == nullptr) {
        RCLCPP_INFO(this->get_logger(), "EtherCAT2 config failed: no data memery");
    } else {
        RCLCPP_INFO(this->get_logger(), "EtherCAT2 config successfully");
    }

    int fd = shm_open("/ecat_shared", O_CREAT | O_RDWR, 0666);
    ftruncate(fd, sizeof(SharedMemory));
    _shm = (SharedMemory*)mmap(
        nullptr,
        sizeof(SharedMemory),
        PROT_READ | PROT_WRITE,
        MAP_SHARED,
        fd,
        0
    );

    if (ismc_ec_init(&_ecat1) == 0 && ismc_ec_init(&_ecat2) == 0) {
        RCLCPP_INFO(this->get_logger(), "EtherCAT initialized successfully");
        _cmd_update_thread = std::thread(&LegCtrlNode::cmd_update_loop, this);
        _sync_timer_loop = std::thread(&LegCtrlNode::sync_timer_loop, this);
        _front_leg_ctrl_thread = std::thread(&LegCtrlNode::front_leg_ctrl_loop, this);
        _back_leg_ctrl_thread = std::thread(&LegCtrlNode::back_leg_ctrl_loop, this);
        int ret = bind_thread_to_core(_front_leg_ctrl_thread, 14);
        ret |= bind_thread_to_core(_back_leg_ctrl_thread, 15);
        if (ret) {
            RCLCPP_INFO(this->get_logger(), "Bind to core failed");
        } else {
            RCLCPP_INFO(this->get_logger(), "Bind to core successfully");
        }
    }
    /* joytick test */
    // teleop_sub_ = this->create_subscription<wquad_msgs::msg::Teleoperate>(
    //     "/wquad/teleoperate", 10, std::bind(&LegCtrlNode::wquad_teleop_callback, this, std::placeholders::_1));
    // if (rclcpp::ok()) {
    //     RCLCPP_INFO(this->get_logger(), "Leg control node is running");
    // }
}

LegCtrlNode::~LegCtrlNode() {
    if (_cmd_update_thread.joinable()) {
        _cmd_update_thread.join();
    }
    if (_sync_timer_loop.joinable()) {
        _sync_timer_loop.join();
    }
    if (_front_leg_ctrl_thread.joinable()) {
        _front_leg_ctrl_thread.join();
    }
    if (_back_leg_ctrl_thread.joinable()) {
        _back_leg_ctrl_thread.join();
    }
    RCLCPP_INFO(this->get_logger(), "Leg control node is shutting down");
}

void LegCtrlNode::front_leg_ctrl_loop(void) {
    while (rclcpp::ok()) {
        {
            std::unique_lock<std::mutex> lock(_cv_mtx);
            _cv.wait(lock, [this] { return _ready.load(); });
            lock.unlock();
        }
        ismc_do_ctrl(&_ecat1);
        ismc_wc_check(&_ecat1);
        {
            std::unique_lock<std::mutex> lock(_cv_mtx);
            _cv.wait(lock, [this] { return !_ready.load(); });
            lock.unlock();
        }
    }
}
void LegCtrlNode::back_leg_ctrl_loop(void) {
    while (rclcpp::ok()) {
        {
            std::unique_lock<std::mutex> lock(_cv_mtx);
            _cv.wait(lock, [this] { return _ready.load(); });
            lock.unlock();
        }
        ismc_do_ctrl(&_ecat2);
        ismc_wc_check(&_ecat2);
        {
            std::unique_lock<std::mutex> lock(_cv_mtx);
            _cv.wait(lock, [this] { return !_ready.load(); });
            lock.unlock();
        }
    }
}
void LegCtrlNode::sync_timer_loop(void) {
    while (rclcpp::ok()) {
        auto start = std::chrono::high_resolution_clock::now();
        uint8_t local_ctrl_idx = ctrl_idx.load(std::memory_order_acquire);
        uint8_t next_status_idx = 1 - status_idx.load(std::memory_order_relaxed);
        _ecat1._data.ctrl = ecat1_ctrl_buf[local_ctrl_idx];
        _ecat1._data.status = ecat1_status_buf[next_status_idx];
        _ecat2._data.ctrl = ecat2_ctrl_buf[local_ctrl_idx];
        _ecat2._data.status = ecat2_status_buf[next_status_idx];

        _ready.store(true); 
        _cv.notify_all();
        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        auto sleep_time = std::chrono::microseconds(500 - duration.count());
        if (sleep_time.count() > 0) std::this_thread::sleep_for(sleep_time);

        _ready.store(false);
        _cv.notify_all();
        end = std::chrono::high_resolution_clock::now();
        duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        sleep_time = std::chrono::microseconds(1000 - duration.count());
        if (sleep_time.count() > 0) std::this_thread::sleep_for(sleep_time);

        status_idx.store(next_status_idx, std::memory_order_release);
    }
}
void LegCtrlNode::cmd_update_loop(void) {
    while (rclcpp::ok()) {
        auto start = std::chrono::high_resolution_clock::now();
        uint8_t local_status_idx = status_idx.load(std::memory_order_acquire);
        uint8_t next_ctrl_idx = 1 - ctrl_idx.load(std::memory_order_relaxed);
        _ecat1._data = {ecat1_ctrl_buf[next_ctrl_idx], ecat1_status_buf[local_status_idx]};
        _ecat2._data = {ecat2_ctrl_buf[next_ctrl_idx], ecat2_status_buf[local_status_idx]};
        if (_ecat1._data.status[0].statusword != 0 && _ecat1._data.status[1].statusword != 0 && \
            _ecat1._data.status[2].statusword != 0 && _ecat1._data.status[3].statusword != 0 && \
            _ecat1._data.status[4].statusword != 0 && _ecat1._data.status[5].statusword != 0 && \
            _ecat1._data.status[6].statusword != 0 && _ecat1._data.status[7].statusword != 0 && \
            _ecat2._data.status[0].statusword != 0 && _ecat2._data.status[1].statusword != 0 && \
            _ecat2._data.status[2].statusword != 0 && _ecat2._data.status[3].statusword != 0 && \
            _ecat2._data.status[4].statusword != 0 && _ecat2._data.status[5].statusword != 0 && \
            _ecat2._data.status[6].statusword != 0 && _ecat2._data.status[7].statusword != 0 ) {
            /* joytick test */
            // if (act_stand_up == 1)
            // {
            //     wquad_standup_demo(&_ecat1);
            //     wquad_standup_demo(&_ecat2);
            // }
            // if (act_squat_dn == 1)
            // {
            //     wquad_squatdown_demo(&_ecat1);
            //     wquad_squatdown_demo(&_ecat2);
            // }
            double cmd_pos,cmd_vel,cmd_tau;
            for (uint8_t i = 0; i < _ecat1.slave_num; i++) {
                cmd_pos = cmd_vel = cmd_tau = 0;
                cmd_pos = _shm->cmd_pos[i].load();
                cmd_vel = _shm->cmd_vel[i].load();
                cmd_tau = _shm->cmd_tau[i].load();
                // if (cmd_tau != 0) {
                //     _ecat1._data.ctrl[i].target_torque = cmd_tau;
                //     _ecat1._data.ctrl[i].target_mode = 4;
                // } else if (cmd_pos != 0) {
                //     _ecat1._data.ctrl[i].target_position = cmd_pos;
                //     _ecat1._data.ctrl[i].profile_velocity = 10000;
                //     _ecat1._data.ctrl[i].target_mode = 1;
                // } else {
                //     _ecat1._data.ctrl[i].target_velocity = cmd_vel;
                //     _ecat1._data.ctrl[i].target_mode = 3;
                // }
            _shm->state_pos[i].store(_ecat1._data.status[i].actual_postion);
            _shm->state_vel[i].store(_ecat1._data.status[i].actual_velocity);
            _shm->state_tau[i].store(_ecat1._data.status[i].actual_torque);
            }
            for (uint8_t i = 0; i < _ecat2.slave_num; i++) {
                cmd_pos = cmd_vel = cmd_tau = 0;
                cmd_pos = _shm->cmd_pos[i+8].load();
                cmd_vel = _shm->cmd_vel[i+8].load();
                cmd_tau = _shm->cmd_tau[i+8].load();
                // if (cmd_tau != 0) {
                //     _ecat2._data.ctrl[i].target_torque = cmd_tau;
                //     _ecat2._data.ctrl[i].target_mode = 4;
                // } else if (cmd_pos != 0) {
                //     _ecat2._data.ctrl[i].target_position = cmd_pos;
                //     _ecat2._data.ctrl[i].profile_velocity = 10000;
                //     _ecat2._data.ctrl[i].target_mode = 1;
                // } else {
                //     _ecat2._data.ctrl[i].target_velocity = cmd_vel;
                //     _ecat2._data.ctrl[i].target_mode = 3;
                // }
            _shm->state_pos[i+8].store(_ecat2._data.status[i].actual_postion);
            _shm->state_vel[i+8].store(_ecat2._data.status[i].actual_velocity);
            _shm->state_tau[i+8].store(_ecat2._data.status[i].actual_torque);
            }
            // wquad_status_update(&_ecat1);
            // wquad_status_update(&_ecat2);
        } else {
            wquad_status_update(&_ecat1);
            wquad_status_update(&_ecat2);
        }
        ctrl_idx.store(next_ctrl_idx, std::memory_order_release);
        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        auto sleep_time = std::chrono::microseconds(1000 - duration.count());
        if (sleep_time.count() > 0) std::this_thread::sleep_for(sleep_time);
    }
}


/* joytick test */
// void LegCtrlNode::wquad_teleop_callback(const wquad_msgs::msg::Teleoperate msg) {
//     if (msg.gait_mode == 1) {
//         odom.velc_x = msg.velc_x;
//         odom.velc_y = msg.velc_y;
//         odom.omiga_z = msg.omiga_z;
//     }
//     if (msg.stand_up == 1 /* && act_squat_dn == 0 */) {
//         act_squat_dn = 0;
//         act_stand_up = 1;
//     }
//     if (msg.squat_dn == 1 /* && act_stand_up == 0 */) {
//         act_stand_up = 0;
//         act_squat_dn = 1;
//     }
// }
