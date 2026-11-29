cmake_minimum_required(VERSION 3.16)
project(robot_description)

find_package(ament_cmake REQUIRED)

# 保留 urdf 与 config 的相邻目录关系，安装后的 Xacro 仍可按相对路径读取 robot.yaml。
install(DIRECTORY urdf config DESTINATION share/${PROJECT_NAME})
ament_package()
