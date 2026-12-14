# 交付文件目录

工作区初始化时为空。以下列出本次交付的全部源文件、配置、中文文档和实测证据。robot_ws/src 仅保留目录占位。

```text
rk3576_robot/
├── .vscode/
│   ├── extensions.json
│   ├── launch.json
│   ├── settings.json
│   └── tasks.json
├── config/
│   ├── apt-packages.txt
│   └── fastdds-peers.xml.in
├── docs/
│   ├── evidence/
│   │   ├── acceptance.json
│   │   ├── customization.json
│   │   ├── gazebo.png
│   │   ├── rviz.png
│   │   └── tf.pdf
│   ├── architecture.md
│   ├── customization.md
│   ├── development_plan.md
│   ├── environment.md
│   ├── files.md
│   ├── interfaces.md
│   ├── rk3576_integration.md
│   ├── test_report.md
│   ├── troubleshooting.md
│   └── vision_results.md
├── robot_ws/
│   └── src/
│       └── .gitkeep
├── scripts/
│   ├── build.sh
│   ├── check_environment.sh
│   ├── common.sh
│   ├── dds_env.sh
│   ├── install_dependencies.sh
│   ├── ros_gdb.sh
│   ├── run_tests.sh
│   ├── session.py
│   ├── start_simulation.sh
│   └── stop_simulation.sh
├── simulation_ws/
│   └── src/
│       ├── robot_bringup/
│       │   ├── launch/
│       │   │   └── simulation.launch.py
│       │   ├── rviz/
│       │   │   └── lab.rviz
│       │   ├── CMakeLists.txt
│       │   └── package.xml
│       ├── robot_dataset/
│       │   ├── CMakeLists.txt
│       │   ├── package.xml
│       │   └── src/capture_pair.cpp
│       ├── robot_description/
│       │   ├── config/
│       │   │   └── robot.yaml
│       │   ├── urdf/
│       │   │   ├── gazebo.xacro
│       │   │   └── robot.urdf.xacro
│       │   ├── CMakeLists.txt
│       │   └── package.xml
│       ├── robot_gazebo/
│       │   ├── config/
│       │   │   ├── bridge.yaml
│       │   │   ├── bridge_qos.yaml
│       │   │   ├── indoor_lab.yaml
│       │   │   └── lab_gui.config
│       │   ├── launch/
│       │   │   └── fortress.launch.py
│       │   ├── robot_gazebo/
│       │   │   ├── __init__.py
│       │   │   └── scene.py
│       │   ├── scripts/
│       │   │   └── spawn_robot.py
│       │   ├── worlds/
│       │   │   └── indoor_lab.sdf.in
│       │   ├── CMakeLists.txt
│       │   └── package.xml
│       └── robot_sim_control/
│           ├── config/
│           │   └── control.yaml
│           ├── include/
│           │   └── robot_sim_control/
│           │       └── guard.hpp
│           ├── src/
│           │   └── control_guard.cpp
│           ├── test/
│           │   └── guard_test.cpp
│           ├── CMakeLists.txt
│           └── package.xml
├── tests/
│   ├── check_project.py
│   ├── customization_checks.py
│   ├── fault_checks.py
│   ├── physics_checks.py
│   ├── runtime.py
│   └── vision_checks.py
├── tools/
│   ├── mock_rk3576.py
│   └── vision/
│       ├── README.md
│       ├── audit.py
│       ├── board_live.py
│       ├── classes.yaml
│       ├── collect.py
│       ├── compare.py
│       ├── deploy.sh
│       ├── detector.py
│       ├── export_model.py
│       ├── geometry_check.py
│       ├── install.sh
│       ├── motion_sample.py
│       ├── predict.py
│       ├── release.py
│       ├── train.py
│       └── world.py
├── .gitignore
├── AGENTS.md
└── README.md
```

运行产生的 simulation_ws/build、install、log 分别保存编译产物、工作区环境和 Colcon 记录。.run 保存本项目脚本的实例标识、运行日志及历次自动验收输出，.work 存放本地检查的临时文件。以上目录由 .gitignore 排除。包的分发许可证留待项目所有者指定。
