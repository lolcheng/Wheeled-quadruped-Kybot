#pragma once

#include "hardware_interface/system_interface.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <barrier>
#include "SpinLock.h"
#include "Leg.h"
#include "SerialParse.h"
#include <fcntl.h> // For O_RDWR, O_NOCTTY, O_SYNC
#include <linux/serial.h>
#include "serial/serial.h"
#include <sys/ioctl.h>
#include <sys/types.h> // For open()
#include <termios.h>   // POSIX terminal control definitions
#include <unistd.h>    // write(), read(), close()

#define BUF_SIZE 216 // 1帧54字节数据

class HardwareKy : public hardware_interface::SystemInterface
{
public:
    HardwareKy();

    CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;
    hardware_interface::return_type write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override;

    virtual ~HardwareKy();

private:
    // 服务回调函数
    void startEthercat();
    void stopEthercat();
    void stopEthercatMaster();
    // EtherCAT初始化
    bool initializeEthercat();
    // 清理EtherCAT资源
    void cleanupEthercat();
    // EtherCAT通信循环
    void ethercatLoop(int thread_id, LegInfo *leg_info, Leg *leg);
    // 处理过程数据
    void processData(LegInfo *, int64_t time_ns, Leg *leg);
    // 4个线程内存屏障结束回调函数，在回调函数中汇总每个电机的数据
    void DoBarrierCallBck();

    uint8_t *ring_pointer(uint8_t chanel);

    void ring_write(const uint8_t data, uint8_t chanel);
    int ring_available(uint8_t chanel);

    uint8_t ring_read(uint8_t chanel);
    int ring_space(uint8_t chanel);

    int configureLowLatencyMode(const std::string &port);
    // 串口读取函数，运行在独立线程
    void serialReadLoop();
    void serial_init();
    int InitIMU();
    /**
     * 解码函数
     */
    void data_extraction(void);
    /**
     * 解码状态机
     */
    void imu_rx(unsigned char data);
    /**
     * 命令通用函数，包含6个32位参数
     */
    void Send_CMD_LONG(uint16_t cmd_id, float cm1, float cm2, uint32_t cm3, uint32_t cm4, int32_t cm5, int32_t cm6);

private:
    // 配置信息
    std::string config_file_;
    std::string ifname_;
    int cycle_time_ns_;

    // 线程控制
    std::vector<std::thread> worker_threads_;
    std::atomic<bool> running_{false};
    std::mutex mutex_;
    std::condition_variable cv_;
    // 内存屏障
    std::unique_ptr<std::barrier<std::function<void()>>> barrier_;

    // DogLegsDataInfo legs_data_info_;
    LegInfo left_front_leg_info_;
    LegInfo left_back_leg_info_;
    LegInfo right_front_leg_info_;
    LegInfo right_back_leg_info_;

    SpinLock spin_lock_;
    std::vector<double> imu_states_;
    std::vector<double> foot_force_;

    std::vector<double> joints_torque_command_;
    std::vector<double> joints_position_command_;
    std::vector<double> joints_velocities_command_;
    std::vector<double> joints_kp_command_;
    std::vector<double> joints_kd_command_;

    std::vector<double> joints_position_;
    std::vector<double> joints_velocities_;
    std::vector<double> joints_effort_;

    std::unordered_map<std::string, std::vector<std::string>> joints_interfaces = {
        {"position", {}},
        {"velocity", {}},
        {"effort", {}}};

    Leg *left_leg_;
    Leg *right_leg_;

    // IMU Info
    uint8_t rx_imu_buffer[BUF_SIZE];
    _RINGBUF ringbuf_ch[2];
    serial::Serial sp;
    std::mutex ring_mutex;     // 互斥锁保护环形缓冲区
    std::thread serial_thread; // 串口接收线程
    int baud_rate = 460800;
    std::string imu_port;
    ParseUnion rxdata_union;
    ParseStruct _parse;
    imu_data acc, gyro, quat;
    MULTI_LONG_CMD_STRUCT data_cmd_long;
    bool imu_running_ = true;
};