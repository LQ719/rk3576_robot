cmake_minimum_required(VERSION 3.16)
project(robot_bringup)

find_package(ament_cmake REQUIRED)

# 两类资源一同安装，启动入口通过 ament 索引定位 RViz 配置。
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
ament_package()
