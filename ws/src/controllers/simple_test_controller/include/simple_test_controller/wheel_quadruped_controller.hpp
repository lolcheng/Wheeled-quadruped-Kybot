#pragma once

#include <string>
#include <vector>
#include <memory>
#include <unordered_set>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace wheel_quadruped_controller
{

class WheelQuadrupedController : public controller_interface::ControllerInterface
{
public:
  WheelQuadrupedController();

  // ControllerInterface overrides
  controller_interface::CallbackReturn on_init() override;            // (some versions: init)
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // helper: parse joint lists and classify which joint is leg/wheel/effort-target
  bool configure_joints_from_params();

  // joint meta
  std::vector<std::string> joint_names_;
  std::unordered_set<std::string> wheel_joints_;   // velocity
  std::unordered_set<std::string> effort_joints_;  // torque
  std::unordered_set<std::string> leg_joints_;     // position
  /* interface index maps */
  std::unordered_map<std::string, size_t> state_index_;
  std::unordered_map<std::string, size_t> command_index_;
  // local buffers (mirrors)
  std::vector<double> pos_cmd_;
  std::vector<double> vel_cmd_;
  std::vector<double> eff_cmd_;

  // controller params (example)
  double publish_rate_hz_{500.0};
  rclcpp::Logger logger_{rclcpp::get_logger("WheelQuadrupedController")};
};

} // namespace wheel_quadruped_controller

// plugin export (some ros2 versions need different macro; this is standard)
PLUGINLIB_EXPORT_CLASS(wheel_quadruped_controller::WheelQuadrupedController, controller_interface::ControllerInterface)
