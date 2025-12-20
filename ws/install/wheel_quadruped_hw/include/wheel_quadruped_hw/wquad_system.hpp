#pragma once
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/macros.hpp>
#include "ecat_common/ec_shared_memory.hpp"

namespace wheel_quadruped_hw
{

class WheelQuadrupedSystem : public hardware_interface::SystemInterface
{
private:
    SharedMemory *shm_;
    size_t num_joints_;
    std::vector<double> cmd_pos_;
    std::vector<double> cmd_vel_;
    std::vector<double> cmd_tau_;
    std::vector<double> state_pos_;
    std::vector<double> state_vel_;
    std::vector<double> state_tau_;

public:
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo &info) override;
    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State &previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State &previous_state) override;
    
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
    
    hardware_interface::return_type read(
        const rclcpp::Time &time, const rclcpp::Duration &period) override;
    hardware_interface::return_type write(
        const rclcpp::Time &time, const rclcpp::Duration &period) override;
    
};

}

