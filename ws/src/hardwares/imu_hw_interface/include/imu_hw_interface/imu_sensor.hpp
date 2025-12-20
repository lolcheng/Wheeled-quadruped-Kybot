#pragma once

#include <hardware_interface/sensor_interface.hpp>
#include <imu_common/imu_common.hpp>
#include <rclcpp/macros.hpp>

namespace imu_hw_interface
{

class ImuSensor : public hardware_interface::SensorInterface
{
public:
  // RCLCPP_SHARED_PTR_DEFINITIONS(ImuSensor);

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  // imu data
  double orientation_[4];     // x y z w
  double angular_velocity_[3];
  double linear_acceleration_[3];

  imu_shm * shm_{nullptr};
};

} // namespace imu_hw_interface
