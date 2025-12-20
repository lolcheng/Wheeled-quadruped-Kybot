#include "simple_test_controller/wheel_quadruped_controller.hpp"

namespace wheel_quadruped_controller
{

WheelQuadrupedController::WheelQuadrupedController() : ControllerInterface() {

}

controller_interface::CallbackReturn WheelQuadrupedController::on_init()
{
  // nothing heavy here; you can read params from ROS here if needed
  RCLCPP_INFO(logger_, "WheelQuadrupedController: on_init");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn WheelQuadrupedController::on_configure(const rclcpp_lifecycle::State &)
{
  // load parameters from parameter server (controller manager node will pass them)
  // Typical params: joint list (from YAML), wheel_joints, effort_joints
  RCLCPP_INFO(logger_, "WheelQuadrupedController: on_configure");

  // read joint_names from parameters (controller manager forwards controller-specific params)
  if (!get_node()->get_parameter("joints", joint_names_)) {
    RCLCPP_ERROR(logger_, "Parameter 'joints' is required for WheelQuadrupedController");
    return controller_interface::CallbackReturn::ERROR;
  }

  // optional lists: wheels, efforts (if not provided, infer by name or indices)
  std::vector<std::string> wheels, efforts;
  get_node()->get_parameter_or("wheel_joints", wheels, std::vector<std::string>{});
  get_node()->get_parameter_or("effort_joints", efforts, std::vector<std::string>{});

  for (auto &j : wheels) wheel_joints_.insert(j);
  for (auto &j : efforts) effort_joints_.insert(j);

  // classify remaining joints as leg joints (position)
  for (auto &j : joint_names_) {
    if (wheel_joints_.count(j) == 0 && effort_joints_.count(j) == 0) {
      leg_joints_.insert(j);
    }
  }

  // allocate buffers (indexes map to joint_names_)
  const size_t n = joint_names_.size();
  pos_cmd_.assign(n, 0.0);
  vel_cmd_.assign(n, 0.0);
  eff_cmd_.assign(n, 0.0);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration WheelQuadrupedController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto &j : joint_names_) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_POSITION);
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_VELOCITY);
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return cfg;
}

controller_interface::InterfaceConfiguration WheelQuadrupedController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto &j : joint_names_) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_POSITION);
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_VELOCITY);
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return cfg;
}

controller_interface::CallbackReturn WheelQuadrupedController::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(logger_, "WheelQuadrupedController: on_activate");
  // initialize command buffers from current state to avoid jumps
    for (size_t i = 0; i < state_interfaces_.size(); ++i) {
      state_index_[state_interfaces_[i].get_name()] = i;
    }
    for (size_t i = 0; i < command_interfaces_.size(); ++i) {
      command_index_[command_interfaces_[i].get_name()] = i;
    }
  /* initialize commands from state */
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    const auto & j = joint_names_[i];

    double q = state_interfaces_[state_index_[j + "/position"]].get_value();
    double dq = state_interfaces_[state_index_[j + "/velocity"]].get_value();

    pos_cmd_[i] = q;
    vel_cmd_[i] = dq;
    eff_cmd_[i] = 0.0;

    command_interfaces_[command_index_[j + "/position"]].set_value(q);
    command_interfaces_[command_index_[j + "/velocity"]].set_value(dq);
    command_interfaces_[command_index_[j + "/effort"]].set_value(0.0);
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn WheelQuadrupedController::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(logger_, "WheelQuadrupedController: on_deactivate");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type WheelQuadrupedController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    const auto & j = joint_names_[i];

    double q  = state_interfaces_[state_index_[j + "/position"]].get_value();
    double dq = state_interfaces_[state_index_[j + "/velocity"]].get_value();

    if (wheel_joints_.count(j)) {
      /* CSV: wheel velocity */
      double v_des = 0.0;  // TODO: from planner
      vel_cmd_[i] = v_des;
      command_interfaces_[command_index_[j + "/velocity"]].set_value(v_des);

    } else if (effort_joints_.count(j)) {
      /* CST: torque (PD example) */
      double q_des = q;
      double dq_des = 0.0;
      double kp = 10.0;
      double kd = 0.5;

      double tau = kp * (q_des - q) + kd * (dq_des - dq);
      eff_cmd_[i] = tau;
      command_interfaces_[command_index_[j + "/effort"]].set_value(tau);

    } else {
      /* CSP: leg position */
      double q_des = q;  // TODO: from gait
      pos_cmd_[i] = q_des;
      command_interfaces_[command_index_[j + "/position"]].set_value(q_des);
    }
  }

  return controller_interface::return_type::OK;
}

} // namespace wheel_quadruped_controller


