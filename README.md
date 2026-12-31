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





