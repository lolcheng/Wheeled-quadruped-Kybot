#include "wheel_quadruped_hw/wquad_system.hpp"
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

namespace wheel_quadruped_hw 
{

hardware_interface::CallbackReturn 
WheelQuadrupedSystem::on_init(const hardware_interface::HardwareInfo &info) {
    info_ = info;
    num_joints_ = info_.joints.size();

    int fd = shm_open("/ecat_shared", O_RDWR, 0666);

    shm_ = (SharedMemory *)mmap(
        nullptr,
        sizeof(SharedMemory),
        PROT_READ | PROT_WRITE,
        MAP_SHARED,
        fd,
        0
    );

    state_pos_.resize(num_joints_);
    state_vel_.resize(num_joints_);
    state_tau_.resize(num_joints_);
    cmd_pos_.resize(num_joints_);
    cmd_vel_.resize(num_joints_);
    cmd_tau_.resize(num_joints_);

    cmd_pos_.assign(num_joints_, 0.0);
    cmd_vel_.assign(num_joints_, 0.0);
    cmd_tau_.assign(num_joints_, 0.0);
    state_pos_.assign(num_joints_, 0.0);
    state_vel_.assign(num_joints_, 0.0);
    state_tau_.assign(num_joints_, 0.0);

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
WheelQuadrupedSystem::on_activate(const rclcpp_lifecycle::State &previous_state) {
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
WheelQuadrupedSystem::on_deactivate(const rclcpp_lifecycle::State &previous_state) {
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
WheelQuadrupedSystem::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (size_t i = 0; i < num_joints_; ++i) {
        state_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION, &state_pos_[i]);
        state_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &state_vel_[i]);
        state_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &state_tau_[i]);
    }
    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
WheelQuadrupedSystem::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for (size_t i = 0; i < num_joints_; ++i) {
        command_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION, &cmd_pos_[i]);
        command_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &cmd_vel_[i]);
        command_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &cmd_tau_[i]);
    }
    return command_interfaces;
}

hardware_interface::return_type 
WheelQuadrupedSystem::read(const rclcpp::Time &, const rclcpp::Duration &) {
    for (size_t i = 0; i < num_joints_; ++i) {
        state_pos_[i] = shm_->state_pos[i].load();
        state_vel_[i] = shm_->state_vel[i].load();
        state_tau_[i] = shm_->state_tau[i].load();  
    }
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type
WheelQuadrupedSystem::write(const rclcpp::Time &, const rclcpp::Duration &) {
    for (size_t i = 0; i < num_joints_; ++i) {
        shm_->cmd_pos[i].store(cmd_pos_[i]);
        shm_->cmd_vel[i].store(cmd_vel_[i]);
        shm_->cmd_tau[i].store(cmd_tau_[i]);
    }
    return hardware_interface::return_type::OK;
}

}

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
  wheel_quadruped_hw::WheelQuadrupedSystem,
  hardware_interface::SystemInterface
)
