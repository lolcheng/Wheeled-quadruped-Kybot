cmake_minimum_required(VERSION 3.10)
project(forsense_imu)

include_directories(
    ./include/
    ${CMAKE_CURRENT_SOURCE_DIR}/../../commons/imu_common/include/
)

add_executable(forsense_imu 
src/main.cpp
src/serial_port.cpp
src/forsense.cpp
)

