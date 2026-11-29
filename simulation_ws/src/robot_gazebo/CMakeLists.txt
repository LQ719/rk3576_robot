cmake_minimum_required(VERSION 3.16)
project(robot_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
# launch 从此 Python 包导入场景生成器，构建阶段也使用相同的 scene.py。
ament_python_install_package(${PROJECT_NAME})

# 已有 world 路径和 model:// URI 继续提供可独立加载的原生 SDF。
set(scene_config ${CMAKE_CURRENT_SOURCE_DIR}/config/indoor_lab.yaml)
set(scene_template ${CMAKE_CURRENT_SOURCE_DIR}/worlds/indoor_lab.sdf.in)
set(generator ${CMAKE_CURRENT_SOURCE_DIR}/robot_gazebo/scene.py)
set(generated ${CMAKE_CURRENT_BINARY_DIR}/generated)
# 以世界文件为构建输出，生成器、模板或默认场景有修改时同步重新导出模型库。
add_custom_command(OUTPUT ${generated}/worlds/indoor_lab.sdf
  COMMAND ${Python3_EXECUTABLE} ${generator} ${scene_config} ${generated} --template ${scene_template}
  DEPENDS ${generator} ${scene_config} ${scene_template}
  VERBATIM)
add_custom_target(lab_assets ALL DEPENDS ${generated}/worlds/indoor_lab.sdf)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
# 安装模板供启动时按用户配置生成世界，默认模型和世界同时供直接加载。
install(FILES ${scene_template} DESTINATION share/${PROJECT_NAME}/worlds)
install(DIRECTORY ${generated}/models ${generated}/worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/spawn_robot.py DESTINATION lib/${PROJECT_NAME})
ament_package()
