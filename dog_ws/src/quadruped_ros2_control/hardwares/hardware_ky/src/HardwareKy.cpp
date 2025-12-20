
#include "HardwareKy.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

/**
 * crc32?????
 */
static const uint32_t crc32_tab[] = {
    0x00000000, 0x77073096, 0xee0e612c, 0x990951ba, 0x076dc419, 0x706af48f, 0xe963a535, 0x9e6495a3, 0x0edb8832,
    0x79dcb8a4, 0xe0d5e91e, 0x97d2d988, 0x09b64c2b, 0x7eb17cbd, 0xe7b82d07, 0x90bf1d91, 0x1db71064, 0x6ab020f2,
    0xf3b97148, 0x84be41de, 0x1adad47d, 0x6ddde4eb, 0xf4d4b551, 0x83d385c7, 0x136c9856, 0x646ba8c0, 0xfd62f97a,
    0x8a65c9ec, 0x14015c4f, 0x63066cd9, 0xfa0f3d63, 0x8d080df5, 0x3b6e20c8, 0x4c69105e, 0xd56041e4, 0xa2677172,
    0x3c03e4d1, 0x4b04d447, 0xd20d85fd, 0xa50ab56b, 0x35b5a8fa, 0x42b2986c, 0xdbbbc9d6, 0xacbcf940, 0x32d86ce3,
    0x45df5c75, 0xdcd60dcf, 0xabd13d59, 0x26d930ac, 0x51de003a, 0xc8d75180, 0xbfd06116, 0x21b4f4b5, 0x56b3c423,
    0xcfba9599, 0xb8bda50f, 0x2802b89e, 0x5f058808, 0xc60cd9b2, 0xb10be924, 0x2f6f7c87, 0x58684c11, 0xc1611dab,
    0xb6662d3d, 0x76dc4190, 0x01db7106, 0x98d220bc, 0xefd5102a, 0x71b18589, 0x06b6b51f, 0x9fbfe4a5, 0xe8b8d433,
    0x7807c9a2, 0x0f00f934, 0x9609a88e, 0xe10e9818, 0x7f6a0dbb, 0x086d3d2d, 0x91646c97, 0xe6635c01, 0x6b6b51f4,
    0x1c6c6162, 0x856530d8, 0xf262004e, 0x6c0695ed, 0x1b01a57b, 0x8208f4c1, 0xf50fc457, 0x65b0d9c6, 0x12b7e950,
    0x8bbeb8ea, 0xfcb9887c, 0x62dd1ddf, 0x15da2d49, 0x8cd37cf3, 0xfbd44c65, 0x4db26158, 0x3ab551ce, 0xa3bc0074,
    0xd4bb30e2, 0x4adfa541, 0x3dd895d7, 0xa4d1c46d, 0xd3d6f4fb, 0x4369e96a, 0x346ed9fc, 0xad678846, 0xda60b8d0,
    0x44042d73, 0x33031de5, 0xaa0a4c5f, 0xdd0d7cc9, 0x5005713c, 0x270241aa, 0xbe0b1010, 0xc90c2086, 0x5768b525,
    0x206f85b3, 0xb966d409, 0xce61e49f, 0x5edef90e, 0x29d9c998, 0xb0d09822, 0xc7d7a8b4, 0x59b33d17, 0x2eb40d81,
    0xb7bd5c3b, 0xc0ba6cad, 0xedb88320, 0x9abfb3b6, 0x03b6e20c, 0x74b1d29a, 0xead54739, 0x9dd277af, 0x04db2615,
    0x73dc1683, 0xe3630b12, 0x94643b84, 0x0d6d6a3e, 0x7a6a5aa8, 0xe40ecf0b, 0x9309ff9d, 0x0a00ae27, 0x7d079eb1,
    0xf00f9344, 0x8708a3d2, 0x1e01f268, 0x6906c2fe, 0xf762575d, 0x806567cb, 0x196c3671, 0x6e6b06e7, 0xfed41b76,
    0x89d32be0, 0x10da7a5a, 0x67dd4acc, 0xf9b9df6f, 0x8ebeeff9, 0x17b7be43, 0x60b08ed5, 0xd6d6a3e8, 0xa1d1937e,
    0x38d8c2c4, 0x4fdff252, 0xd1bb67f1, 0xa6bc5767, 0x3fb506dd, 0x48b2364b, 0xd80d2bda, 0xaf0a1b4c, 0x36034af6,
    0x41047a60, 0xdf60efc3, 0xa867df55, 0x316e8eef, 0x4669be79, 0xcb61b38c, 0xbc66831a, 0x256fd2a0, 0x5268e236,
    0xcc0c7795, 0xbb0b4703, 0x220216b9, 0x5505262f, 0xc5ba3bbe, 0xb2bd0b28, 0x2bb45a92, 0x5cb36a04, 0xc2d7ffa7,
    0xb5d0cf31, 0x2cd99e8b, 0x5bdeae1d, 0x9b64c2b0, 0xec63f226, 0x756aa39c, 0x026d930a, 0x9c0906a9, 0xeb0e363f,
    0x72076785, 0x05005713, 0x95bf4a82, 0xe2b87a14, 0x7bb12bae, 0x0cb61b38, 0x92d28e9b, 0xe5d5be0d, 0x7cdcefb7,
    0x0bdbdf21, 0x86d3d2d4, 0xf1d4e242, 0x68ddb3f8, 0x1fda836e, 0x81be16cd, 0xf6b9265b, 0x6fb077e1, 0x18b74777,
    0x88085ae6, 0xff0f6a70, 0x66063bca, 0x11010b5c, 0x8f659eff, 0xf862ae69, 0x616bffd3, 0x166ccf45, 0xa00ae278,
    0xd70dd2ee, 0x4e048354, 0x3903b3c2, 0xa7672661, 0xd06016f7, 0x4969474d, 0x3e6e77db, 0xaed16a4a, 0xd9d65adc,
    0x40df0b66, 0x37d83bf0, 0xa9bcae53, 0xdebb9ec5, 0x47b2cf7f, 0x30b5ffe9, 0xbdbdf21c, 0xcabac28a, 0x53b39330,
    0x24b4a3a6, 0xbad03605, 0xcdd70693, 0x54de5729, 0x23d967bf, 0xb3667a2e, 0xc4614ab8, 0x5d681b02, 0x2a6f2b94,
    0xb40bbe37, 0xc30c8ea1, 0x5a05df1b, 0x2d02ef8d};

/**
 * crc32??????
 */
uint32_t crc_crc32(uint32_t crc, const uint8_t *buf, uint32_t size)
{
    for (uint32_t i = 0; i < size; i++)
    {
        crc = crc32_tab[(crc ^ buf[i]) & 0xff] ^ (crc >> 8);
    }

    return crc;
}

HardwareKy::HardwareKy()
    : imu_port("/dev/ttyUSB0")
{
    left_leg_ = new Leg();
    // right_leg_ = new Leg();

    cycle_time_ns_ = 1000000;
    // barrier_ = std::make_unique<std::barrier<std::function<void()>>>(2, std::bind(&HardwareKy::DoBarrierCallBck, this));
    barrier_ = std::make_unique<std::barrier<std::function<void()>>>(1, std::bind(&HardwareKy::DoBarrierCallBck, this));

    RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "Init finish");
}

HardwareKy::~HardwareKy()
{
    imu_running_ = false;
    delete left_leg_;
    if (serial_thread.joinable())
        serial_thread.join();
    sp.close();
    // delete right_leg_;
}

// ??????????
void HardwareKy::startEthercat()
{
    if (running_)
    {
        return;
    }

    if (initializeEthercat())
    {
        running_ = true;
        worker_threads_.emplace_back(std::thread(&HardwareKy::ethercatLoop, this, 5, &this->left_front_leg_info_, this->left_leg_));
        // worker_threads_.emplace_back(std::thread(&HardwareKy::ethercatLoop, this, 6, &this->left_back_leg_info_));
        // worker_threads_.emplace_back(std::thread(&HardwareKy::ethercatLoop, this, 7, &this->right_front_leg_info_));
        // worker_threads_.emplace_back(std::thread(&HardwareKy::ethercatLoop, this, 8, &this->right_back_leg_info_));

        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "EtherCAT start successed");
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), "EtherCATstart failed");
    }
}

void HardwareKy::stopEthercat()
{
    stopEthercatMaster();

    RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "EtherCAT master stop");
}

void HardwareKy::stopEthercatMaster()
{
    if (!running_)
        return;

    running_ = false;
    if (worker_threads_.size() > 0)
    {
        for (auto &th : worker_threads_)
        {
            if (th.joinable())
                th.join();
        }
        worker_threads_.clear();
    }
}

// EtherCAT?????
bool HardwareKy::initializeEthercat()
{
    return true;
}

// ????EtherCAT???
void HardwareKy::cleanupEthercat()
{
}

// EtherCAT??????
void HardwareKy::ethercatLoop(int thread_id, LegInfo *leg_info, Leg *leg)
{
    // ?????????CPU????
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(thread_id, &cpuset);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), "bind %d cpu failed", thread_id);
        return;
    }

    // ????????????
    struct timespec cycle_time = {};
    clock_gettime(CLOCK_MONOTONIC, &cycle_time);

    // ??????????
    cycle_time.tv_nsec += cycle_time_ns_;
    while (cycle_time.tv_nsec >= 1000000000)
    {
        cycle_time.tv_nsec -= 1000000000;
        cycle_time.tv_sec++;
    }

    // ?????
    while (running_ && rclcpp::ok())
    {
        // ???????????????
        // ????????????§Ø??clock_nanosleep ???? -1 ?????? errno ? EINTR????? remain ??›¥¦Ä??????????
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &cycle_time, NULL);
        // ??????????????4????
        barrier_->arrive_and_wait();
        // ????????
        processData(leg_info, (int64_t)cycle_time.tv_sec * 1e9 + cycle_time.tv_nsec, leg);
        // ???????????????
        cycle_time.tv_nsec += cycle_time_ns_;
        while (cycle_time.tv_nsec >= 1000000000)
        {
            cycle_time.tv_nsec -= 1000000000;
            cycle_time.tv_sec++;
        }
    }
}

// ????????????
void HardwareKy::processData(LegInfo *leg_info, int64_t time_ns, Leg *leg)
{
    if (nullptr == leg)
        return;
    // ??§Õ?????????????????
    leg->do_rt_task(leg_info);
    leg->SetMasterClock(time_ns);
}

void HardwareKy::DoBarrierCallBck()
{
    // printf("DoBarrierCallBck\n");
    //  ????????
    for (int i = 0; i < LEGJOINTSNUMBER; ++i)
    {
        joints_position_[i] = left_front_leg_info_.data_info_[i].joint_position_;
        joints_position_[i + LEGJOINTSNUMBER] = left_back_leg_info_.data_info_[i].joint_position_;
        joints_position_[i + LEGJOINTSNUMBER * 2] = right_front_leg_info_.data_info_[i].joint_position_;
        joints_position_[i + LEGJOINTSNUMBER * 3] = right_back_leg_info_.data_info_[i].joint_position_;

        joints_velocities_[i] = left_front_leg_info_.data_info_[i].joint_velocities_;
        joints_velocities_[i + LEGJOINTSNUMBER] = left_back_leg_info_.data_info_[i].joint_velocities_;
        joints_velocities_[i + LEGJOINTSNUMBER * 2] = right_front_leg_info_.data_info_[i].joint_velocities_;
        joints_velocities_[i + LEGJOINTSNUMBER * 3] = right_back_leg_info_.data_info_[i].joint_velocities_;

        joints_effort_[i] = left_front_leg_info_.data_info_[i].joint_effort_;
        joints_effort_[i + LEGJOINTSNUMBER] = left_back_leg_info_.data_info_[i].joint_effort_;
        joints_effort_[i + LEGJOINTSNUMBER * 2] = right_front_leg_info_.data_info_[i].joint_effort_;
        joints_effort_[i + LEGJOINTSNUMBER * 3] = right_back_leg_info_.data_info_[i].joint_effort_;
    }

    for (int i = 0; i < LEGJOINTSNUMBER; ++i)
    {
        left_front_leg_info_.command_info_[i].joint_velocities_command_ = joints_velocities_command_[i];
    }
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn HardwareKy::on_init(
    const hardware_interface::HardwareInfo &info)
{
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
    {
        return CallbackReturn::ERROR;
    }

    joints_torque_command_.assign(LEGJOINTSNUMBER * 4, 0);
    joints_position_command_.assign(LEGJOINTSNUMBER * 4, 0);
    joints_velocities_command_.assign(LEGJOINTSNUMBER * 4, 0);
    joints_kp_command_.assign(LEGJOINTSNUMBER * 4, 0);
    joints_kd_command_.assign(LEGJOINTSNUMBER * 4, 0);

    joints_position_.assign(LEGJOINTSNUMBER * 4, 0);
    joints_velocities_.assign(LEGJOINTSNUMBER * 4, 0);
    joints_effort_.assign(LEGJOINTSNUMBER * 4, 0);

    imu_states_.assign(10, 0);
    foot_force_.assign(4, 0);
    for (int i = 0; i < 4; ++i)
        foot_force_[i] = 0;

    for (const auto &joint : info_.joints)
    {
        for (const auto &interface : joint.state_interfaces)
        {
            joints_interfaces[interface.name].push_back(joint.name);
        }
    }

    startEthercat();
    InitIMU();

    return SystemInterface::on_init(info);
}

std::vector<hardware_interface::StateInterface> HardwareKy::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;

    int ind = 0;
    for (const auto &joint_name : joints_interfaces["position"])
    {
        state_interfaces.emplace_back(joint_name, "position", &joints_position_[ind++]);
    }

    ind = 0;
    for (const auto &joint_name : joints_interfaces["velocity"])
    {
        state_interfaces.emplace_back(joint_name, "velocity", &joints_velocities_[ind++]);
    }

    ind = 0;
    for (const auto &joint_name : joints_interfaces["effort"])
    {
        state_interfaces.emplace_back(joint_name, "effort", &joints_effort_[ind++]);
    }

    // export imu sensor state interface
     spin_lock_.lock();
    for (uint i = 0; i < info_.sensors[0].state_interfaces.size(); i++)
    {
        state_interfaces.emplace_back(
            info_.sensors[0].name, info_.sensors[0].state_interfaces[i].name, &imu_states_[i]);
    }
     spin_lock_.unlock();

    // export foot force sensor state interface
    if (info_.sensors.size() > 1)
    {
        for (uint i = 0; i < info_.sensors[1].state_interfaces.size(); i++)
        {
            state_interfaces.emplace_back(
                info_.sensors[1].name, info_.sensors[1].state_interfaces[i].name, &foot_force_[i]);
        }
    }

    // // export odometer state interface
    // if (info_.sensors.size() > 2)
    // {
    //     // export high state interface
    //     for (uint i = 0; i < info_.sensors[2].state_interfaces.size(); i++)
    //     {
    //         state_interfaces.emplace_back(
    //             info_.sensors[2].name, info_.sensors[2].state_interfaces[i].name, &high_states_[i]);
    //     }
    // }

    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> HardwareKy::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    int ind = 0;
    for (const auto &joint_name : joints_interfaces["position"])
    {
        command_interfaces.emplace_back(joint_name, "position", &joints_position_command_[ind++]);
    }

    ind = 0;
    for (const auto &joint_name : joints_interfaces["velocity"])
    {
        command_interfaces.emplace_back(joint_name, "velocity", &joints_velocities_command_[ind++]);
    }

    ind = 0;
    for (const auto &joint_name : joints_interfaces["effort"])
    {
        command_interfaces.emplace_back(joint_name, "effort", &joints_torque_command_[ind]);
        command_interfaces.emplace_back(joint_name, "kp", &joints_kp_command_[ind]);
        command_interfaces.emplace_back(joint_name, "kd", &joints_kd_command_[ind]);
        ind++;
    }
    return command_interfaces;
}

hardware_interface::return_type HardwareKy::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type HardwareKy::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    return hardware_interface::return_type::OK;
}

//* *******************IMU********************* */

uint8_t *HardwareKy::ring_pointer(uint8_t chanel)
{
    return ringbuf_ch[chanel].RingBuf;
}

void HardwareKy::ring_write(const uint8_t data, uint8_t chanel)
{
    std::lock_guard<std::mutex> lock(ring_mutex);
    ringbuf_ch[chanel].RingBuf[ringbuf_ch[chanel]._tail++] = data;
    if (ringbuf_ch[chanel]._tail == RingNum)
    {
        ringbuf_ch[chanel]._tail = 0;
    }
}

int HardwareKy::ring_available(uint8_t chanel)
{
    int rev_ch = 0;
    rev_ch = ringbuf_ch[chanel]._tail - ringbuf_ch[chanel]._head;
    if (rev_ch < 0)
        rev_ch += RingNum;
    return (rev_ch);
}

uint8_t HardwareKy::ring_read(uint8_t chanel)
{
    std::lock_guard<std::mutex> lock(ring_mutex);
    uint8_t ch;
    ch = ringbuf_ch[chanel].RingBuf[ringbuf_ch[chanel]._head++];
    if (ringbuf_ch[chanel]._head == RingNum)
    {
        ringbuf_ch[chanel]._head = 0;
    }
    return ch;
}
int HardwareKy::ring_space(uint8_t chanel)
{
    return RingNum - ring_available(chanel);
}

int HardwareKy::configureLowLatencyMode(const std::string &port)
{
    int serial_port = open(port.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (serial_port < 0)
    {
        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "Error opening serial port: %s" , strerror(errno));
        return -1;
    }

    // ????????????????
    struct termios tty;
    if (tcgetattr(serial_port, &tty))
    {
        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "Error getting termios attributes: %s" ,  strerror(errno));
        close(serial_port);
        return -1;
    }

    // ?????????????????§Õ???
    cfmakeraw(&tty);
    tty.c_cc[VMIN] = 0;  // ?????????
    tty.c_cc[VTIME] = 0; // ????

    if (tcsetattr(serial_port, TCSANOW, &tty))
    {
        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "Error setting termios attributes: %s" ,  strerror(errno));
        close(serial_port);
        return -1;
    }

    serial_struct ser_info;
    if (ioctl(serial_port, TIOCGSERIAL, &ser_info) < 0)
    {
        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "Error getting serial info: %s" , strerror(errno));
        close(serial_port);
        return -1;
    }

    ser_info.flags |= ASYNC_LOW_LATENCY;

    if (ioctl(serial_port, TIOCSSERIAL, &ser_info) < 0)
    {
        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "Error setting low latency mode: %s" , strerror(errno));
        close(serial_port);
        return -1;
    }

    close(serial_port);
    RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "Low latency mode enabled for port: %d" , port);
    return 0;
}
// ????????????????????????
void HardwareKy::serialReadLoop()
{
    // ?????????CPU????
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(9, &cpuset);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), "bind %d cpu failed", 9);
        return;
    }


    uint8_t local_buffer[BUF_SIZE];
    uint8_t rx_data;
    while (imu_running_ && rclcpp::ok())
    {
        size_t num = sp.available();
        if (num > 0)
        {
            if (num > BUF_SIZE)
                num = BUF_SIZE;
            size_t read_num = sp.read(local_buffer, num);
            // ???????¦Ë?????§Õ??
            // std::lock_guard<std::mutex> lock(ring_mutex);
            for (size_t i = 0; i < read_num; i++)
            {
                ring_write(local_buffer[i], RINGBUF_OF_UART1);
            }

            while (ring_available(RINGBUF_OF_UART1))
            {
                rx_data = ring_read(RINGBUF_OF_UART1);
                imu_rx(rx_data);
            }
            //RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "111111111111111111111111111111111111");
            spin_lock_.lock();
            // imu states
            imu_states_[0] = quat.w; // w
            imu_states_[1] = quat.x; // x
            imu_states_[2] = quat.y; // y
            imu_states_[3] = quat.z; // z
            imu_states_[4] = gyro.x;
            imu_states_[5] = gyro.y;
            imu_states_[6] = gyro.z;
            imu_states_[7] = acc.x;
            imu_states_[8] = acc.y;
            imu_states_[9] = acc.z;
            spin_lock_.unlock();
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::microseconds(500)); // ???????
        }
    }
}

void HardwareKy::serial_init()
{
    try
    {
        sp.setPort(imu_port);
        sp.setBaudrate(baud_rate);
        serial::Timeout timeout = serial::Timeout::simpleTimeout(10);
        sp.setTimeout(timeout);
        sp.setBytesize(serial::eightbits);
        sp.setStopbits(serial::stopbits_one);
        sp.setParity(serial::parity_none);
        sp.open();
    }
    catch (serial::IOException &e)
    {
        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "Unable to open serial port: %s ,Trying again in 5 seconds.", sp.getPort().c_str());
        return;
    }

    if (sp.isOpen())
    {
        sp.flush();
        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "open port: %s, rate: %d ", imu_port.c_str(), baud_rate);
    }
    else
    {
        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "initialize the serial port failed!");
        return;
    }
}

int HardwareKy::InitIMU()
{
    if (configureLowLatencyMode(imu_port) < 0)
    {
        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "configureLowLatencyMode Failed,%s", imu_port);
        return -1;
    }
    serial_init();

    sp.flushInput();                    // ???????????
    sp.flushOutput();                   // ???????????
    Send_CMD_LONG(3, 1, 0, 0, 0, 0, 0); // ???AHRS??????
    for (int i = 0; i < 10; i++)
        sp.write((uint8_t *)&data_cmd_long, sizeof(data_cmd_long));

    Send_CMD_LONG(5, 0, 0, 0, 0, 0, 0); // ???›Ôflash
    for (int i = 0; i < 3; i++)
        sp.write((uint8_t *)&data_cmd_long, sizeof(data_cmd_long));

    Send_CMD_LONG(3, 1, 0, 0, 0, 0, 0); // ??¦Ë??AHRS??????
    for (int i = 0; i < 10; i++)
        sp.write((uint8_t *)&data_cmd_long, sizeof(data_cmd_long));
    sp.flushInput(); // ???????????

    serial_thread = std::thread(&HardwareKy::serialReadLoop, this);
    return 0;
}

/**
 * ??????
 */
void HardwareKy::data_extraction(void)
{
    float attitude[3];
    float imu_data[7];

    /**
     * AHRS?
     */
    if (_parse.id == 0x02)
    {
        acc.x = rxdata_union.AHRS_DATA_9axis.imu[0] * G_TO_M_S2;
        acc.y = -rxdata_union.AHRS_DATA_9axis.imu[1] * G_TO_M_S2;
        acc.z = -rxdata_union.AHRS_DATA_9axis.imu[2] * G_TO_M_S2;
        gyro.x = rxdata_union.AHRS_DATA_9axis.imu[3] * DEG_TO_RAD;
        gyro.y = -rxdata_union.AHRS_DATA_9axis.imu[4] * DEG_TO_RAD;
        gyro.z = -rxdata_union.AHRS_DATA_9axis.imu[5] * DEG_TO_RAD;

        // ??§¹?????????
        const float roll_rad = rxdata_union.AHRS_DATA_9axis.roll * DEG_TO_RAD;
        const float pitch_rad = -rxdata_union.AHRS_DATA_9axis.pitch * DEG_TO_RAD;
        const float yaw_rad = -rxdata_union.AHRS_DATA_9axis.yaw * DEG_TO_RAD;

        const double cy = cos(yaw_rad * 0.5);
        const double sy = sin(yaw_rad * 0.5);
        const double cp = cos(pitch_rad * 0.5);
        const double sp = sin(pitch_rad * 0.5);
        const double cr = cos(roll_rad * 0.5);
        const double sr = sin(roll_rad * 0.5);

        quat.w = cy * cp * cr + sy * sp * sr;
        quat.x = cy * cp * sr - sy * sp * cr;
        quat.y = sy * cp * sr + cy * sp * cr;
        quat.z = sy * cp * cr - cy * sp * sr;
    }
}

/**
 * ????????
 */
void HardwareKy::imu_rx(unsigned char data)
{
    static uint32_t crcAccum = 1;
    switch (_parse.state)
    {
    case IMU_PARSE_STATE_WAIT_SYNC1:
        if (data == IMU_PARSE_STATE_SYNC1_ID)
        {
            _parse.state = IMU_PARSE_STATE_WAIT_SYNC2;
            crcAccum = 1;
            crcAccum = crc_crc32(crcAccum, (uint8_t *)&data, 1);
        }
        break;
    case IMU_PARSE_STATE_WAIT_SYNC2:
        if (data == IMU_PARSE_STATE_SYNC2_ID)
        {
            crcAccum = crc_crc32(crcAccum, (uint8_t *)&data, 1);
            _parse.state = IMU_PARSE_STATE_WAIT_ID1;
        }
        else
        {
            _parse.state = IMU_PARSE_STATE_WAIT_SYNC1;
        }
        break;
    case IMU_PARSE_STATE_WAIT_ID1:
        _parse.id_temp = data;
        crcAccum = crc_crc32(crcAccum, (uint8_t *)&data, 1);
        _parse.state = IMU_PARSE_STATE_WAIT_ID;
        break;

    case IMU_PARSE_STATE_WAIT_ID:
        _parse.id = data << 8 | _parse.id_temp;
        crcAccum = crc_crc32(crcAccum, (uint8_t *)&data, 1);

        _parse.state = IMU_PARSE_STATE_WAIT_LENGTH1;
        break;

    case IMU_PARSE_STATE_WAIT_LENGTH1:
        _parse.length_temp = data;

        crcAccum = crc_crc32(crcAccum, (uint8_t *)&data, 1);
        _parse.state = IMU_PARSE_STATE_WAIT_LENGTH2;

        break;

    case IMU_PARSE_STATE_WAIT_LENGTH2:
        _parse.length = data << 8 | _parse.length_temp;

        crcAccum = crc_crc32(crcAccum, (uint8_t *)&data, 1);
        if (_parse.length > 0 && _parse.length < 10000)
        {
            _parse.count = 0;
            _parse.state = IMU_PARSE_STATE_PAYLOAD;
        }
        else
        {
            _parse.state = IMU_PARSE_STATE_WAIT_SYNC1;
        }
        break;

    case IMU_PARSE_STATE_PAYLOAD:
        *((char *)(rxdata_union.payload) + _parse.count) = data;
        crcAccum = crc_crc32(crcAccum, (uint8_t *)&data, 1);
        if (++_parse.count == _parse.length)
            _parse.state = IMU_PARSE_STATE_CHECK1;
        break;

    case IMU_PARSE_STATE_CHECK1:

        _parse.check_temp1 = data;
        _parse.state = IMU_PARSE_STATE_CHECK2;
        break;

    case IMU_PARSE_STATE_CHECK2:
        _parse.check_temp2 = data;
        _parse.state = IMU_PARSE_STATE_CHECK3;
        break;
    case IMU_PARSE_STATE_CHECK3:
        _parse.check_temp3 = data;
        _parse.state = IMU_PARSE_STATE_CHECK4;
        break;
    case IMU_PARSE_STATE_CHECK4:

        _parse.check = (data << 24) | (_parse.check_temp3 << 16) | (_parse.check_temp2 << 8) | (_parse.check_temp1);

        if (_parse.check == crcAccum)
        {
            data_extraction();
        }

        _parse.state = IMU_PARSE_STATE_WAIT_SYNC1;
        break;

    default:
        break;
    }
}

/**
 * ??????¨²?????????6??32¦Ë????
 */
void HardwareKy::Send_CMD_LONG(uint16_t cmd_id, float cm1, float cm2, uint32_t cm3, uint32_t cm4, int32_t cm5, int32_t cm6)
{
    uint32_t check_crc = 0;

    data_cmd_long.header1 = 0x55;
    data_cmd_long.header2 = 0xaa;
    data_cmd_long.id = cmd_id;
    data_cmd_long.length = sizeof(data_cmd_long) - 10;

    data_cmd_long.param1 = cm1;
    data_cmd_long.param2 = cm2;
    data_cmd_long.param3 = cm3;
    data_cmd_long.param4 = cm4;
    data_cmd_long.param5 = cm5;
    data_cmd_long.param6 = cm6;

    int len = sizeof(data_cmd_long) - 4;
    check_crc = 1;
    data_cmd_long.check_crc = crc_crc32(check_crc, (uint8_t *)(&data_cmd_long), len);
}

//* *******************IMU********************* */

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
    HardwareKy, hardware_interface::SystemInterface)