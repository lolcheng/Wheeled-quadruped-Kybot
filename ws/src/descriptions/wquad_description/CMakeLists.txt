cmake_minimum_required(VERSION 3.10)

project(wquad_description)

find_package(ament_cmake REQUIRED)

install(
		DIRECTORY meshes launch config urdf
		DESTINATION share/${PROJECT_NAME}/
)

ament_package()
