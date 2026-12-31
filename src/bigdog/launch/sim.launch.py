import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('bigdog')
    plugins = os.path.join(get_package_prefix('bigdog'), 'lib')
    if os.environ.get('GAZEBO_PLUGIN_PATH'):
        plugins += os.pathsep + os.environ['GAZEBO_PLUGIN_PATH']
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(share, 'config', 'gait.yaml'),
            description='ROS 2 gait parameter YAML for Bigdog'),
        SetEnvironmentVariable('BIGDOG_PARAMS_FILE', LaunchConfiguration('params_file')),
        DeclareLaunchArgument('gui', default_value='true'),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', share + os.pathsep + os.environ.get('GAZEBO_MODEL_PATH', '')),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', plugins),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', 'file://' + os.path.join(share, 'worlds')),
        ExecuteProcess(cmd=['gzserver', '--verbose', os.path.join(share, 'worlds', 'bigdog.world')],
                       output='screen', emulate_tty=True, on_exit=Shutdown()),
        ExecuteProcess(cmd=['gzclient'], condition=IfCondition(LaunchConfiguration('gui')),
                       output='screen', emulate_tty=True, on_exit=Shutdown()),
    ])
