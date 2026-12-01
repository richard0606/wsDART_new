import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _runtime_overlay():
    """相机参数运行时覆盖层（V-02 配置分层）。

    $DART_CONFIG_DIR/camera_params_runtime.yaml 由 dart_aim_node 的调参 SAVE 写出，
    这里在 camera_params.yaml 之后叠加；不存在就跳过。优先级：
        camera_params.yaml(包内默认) < camera_params_runtime.yaml(调参保存)
    """
    config_dir = os.environ.get('DART_CONFIG_DIR', '')
    if not config_dir:
        return []
    path = os.path.join(config_dir, 'camera_params_runtime.yaml')
    if os.path.isfile(path):
        return [path]
    return []


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('hik_camera'), 'config', 'camera_params.yaml')

    camera_info_url = 'package://hik_camera/config/camera_info.yaml'

    return LaunchDescription([
        DeclareLaunchArgument(name='params_file',
                              default_value=params_file),
        DeclareLaunchArgument(name='camera_info_url',
                              default_value=camera_info_url),
        # 注意：相机侧声明的是 bool 参数。LaunchConfiguration 默认产出字符串，
        # 直接透传会让节点启动时抛 InvalidParameterTypeException
        # （'false' of type 'STRING', expecting type 'BOOL'），必须用
        # ParameterValue(..., value_type=bool) 显式转成布尔。
        DeclareLaunchArgument(name='use_sensor_data_qos',
                              default_value='false'),

        Node(
            package='hik_camera',
            executable='hik_camera_node',
            output='screen',
            emulate_tty=True,
            parameters=[
                LaunchConfiguration('params_file'),
                *_runtime_overlay(),
                {
                    'camera_info_url': LaunchConfiguration('camera_info_url'),
                    'use_sensor_data_qos': ParameterValue(
                        LaunchConfiguration('use_sensor_data_qos'), value_type=bool),
                },
            ],
        )
    ])
