#include "imu_hw_interface/imu_sensor.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

namespace imu_hw_interface
{

hardware_interface::CallbackReturn
ImuSensor::on_init(const hardware_interface::HardwareInfo & info)
{
  info_ = info;

  int fd = shm_open("/imu_shared", O_RDWR, 0666);
  shm_ = (imu_shm *)mmap(
      nullptr,
      sizeof(imu_shm),
      PROT_READ | PROT_WRITE,
      MAP_SHARED,
      fd,
      0
  );

  if (SensorInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
ImuSensor::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> states;
  const std::string & sensor_name = info_.sensors[0].name;
  states.emplace_back(sensor_name, "orientation.x", &orientation_[0]);
  states.emplace_back(sensor_name, "orientation.y", &orientation_[1]);
  states.emplace_back(sensor_name, "orientation.z", &orientation_[2]);
  states.emplace_back(sensor_name, "orientation.w", &orientation_[3]);

  states.emplace_back(sensor_name, "angular_velocity.x", &angular_velocity_[0]);
  states.emplace_back(sensor_name, "angular_velocity.y", &angular_velocity_[1]);
  states.emplace_back(sensor_name, "angular_velocity.z", &angular_velocity_[2]);

  states.emplace_back(sensor_name, "linear_acceleration.x", &linear_acceleration_[0]);
  states.emplace_back(sensor_name, "linear_acceleration.y", &linear_acceleration_[1]);
  states.emplace_back(sensor_name, "linear_acceleration.z", &linear_acceleration_[2]);

  return states;
}

hardware_interface::return_type
ImuSensor::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  orientation_[0] = shm_->qx.load();
  orientation_[1] = shm_->qy.load();
  orientation_[2] = shm_->qz.load();
  orientation_[3] = shm_->qw.load();

  angular_velocity_[0] = shm_->wx.load();
  angular_velocity_[1] = shm_->wy.load();
  angular_velocity_[2] = shm_->wz.load();

  linear_acceleration_[0] = shm_->ax.load();
  linear_acceleration_[1] = shm_->ay.load();
  linear_acceleration_[2] = shm_->az.load();

  return hardware_interface::return_type::OK;
}

} // namespace imu_hw

PLUGINLIB_EXPORT_CLASS(
  imu_hw_interface::ImuSensor,
  hardware_interface::SensorInterface)
