# VMC_Quadruped_Gazebo
Virtual Model Control (VMC) for quadruped robot simulation in Gazebo based on ROS 2.


编译

source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash



启动仿真

source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch bigdog sim.launch.py



按键控制

source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run bigdog bigdog_keys



调参

source /opt/ros/humble/setup.bash
ros2 run rqt_reconfigure rqt_reconfigure

gait.yaml保存参数



目录结构

bigdog/
├── CMakeLists.txt           # 编译规则
├── package.xml              # ROS 2 依赖声明
│
├── include/bigdog/
│   ├── drive.hh             # ★ 步态、PD、逆运动学
│   ├── tuning.hh            # ★ 参数管理、限幅、渐变
│   ├── feedback.hh          # 状态数据结构
│   ├── control.hh           # 键盘事件处理
│   └── ros_bridge.hh        # ROS 2 通信接口声明
│
├── src/
│   ├── plugin.cpp           # ★ Gazebo 主控制程序
│   ├── ros_bridge.cpp       # ROS 2 通信实现
│   └── keys.cpp             # 键盘控制程序入口
│
├── config/
│   └── gait.yaml            # ★ 步态参数配置
│
├── launch/
│   └── sim.launch.py        # 仿真启动入口
│
├── scripts/
│   └── world.py             # ★ 仿真环境生成
│
├── urdf/
│   └── bigdog.urdf          # 机器人机械模型
├── meshes/                  # STL 外观模型
├── worlds/                  # 场景资源
└── test/                    # 自动化测试

