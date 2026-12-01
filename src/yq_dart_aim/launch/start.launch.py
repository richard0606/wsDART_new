import os
import platform

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

UNSET = '__unset__'


def _platform_profile(share_dir):
    """按 CPU 架构选平台 profile（V-42）：RDK X5 是 aarch64，NUC/开发机是 x86_64。"""
    machine = platform.machine().lower()
    name = 'board' if machine in ('aarch64', 'arm64') else 'x86'
    return os.path.join(share_dir, 'config', 'profiles', f'{name}.yaml'), name


def _runtime_overlays():
    """调参 SAVE 的运行时覆盖层（V-02）：存在才叠加，删掉文件即回到打包默认值。

    dart_aim 的相机参数覆盖层由 hik_camera.launch.py 自己叠加，这里只管 dart_aim 自己的。
    """
    config_dir = os.environ.get('DART_CONFIG_DIR', '')
    if not config_dir:
        return []
    path = os.path.join(config_dir, 'params_runtime.yaml')
    return [path] if os.path.isfile(path) else []


def _setup_dart_aim(context, *args, **kwargs):
    """V-14：launch 参数默认 '__unset__'，没显式传就不放进 parameters，
    这样 params.yaml / profiles / runtime 里的 infer_backend、crop_* 才真正生效。"""
    share_dir = get_package_share_directory('yq_dart_aim')
    params_file = os.path.join(share_dir, 'config', 'params.yaml')
    profile_file, profile_name = _platform_profile(share_dir)

    overrides = {}
    for key in ('infer_backend', 'crop_width', 'crop_height'):
        value = LaunchConfiguration(key).perform(context)
        if value and value != UNSET:
            overrides[key] = value
    # 类型：crop_* 必须是 int，infer_backend 是字符串
    typed = {}
    for key, value in overrides.items():
        typed[key] = ParameterValue(value, value_type=int) if key.startswith('crop_') else value

    print(f'[start.launch] 参数分层: params.yaml -> profiles/{profile_name}.yaml'
          f' -> $DART_CONFIG_DIR/params_runtime.yaml；launch 显式覆盖: {sorted(typed.keys()) or "无"}')

    return [
        Node(
            package='yq_dart_aim',
            executable='dart_aim_node',
            name='dart_aim_node',
            parameters=[
                params_file,
                profile_file,
                *_runtime_overlays(),
                typed,
            ],
            output='screen',
        ),
    ]


def generate_launch_description():
    hik_camera_launch = os.path.join(
        get_package_share_directory('hik_camera'),
        'launch',
        'hik_camera.launch.py'
    )

    return LaunchDescription([
        # debug 默认关：板端比赛时不启 foxglove_bridge（它会把全部话题镜像出去吃带宽），
        # 需要看图时 ros2 launch yq_dart_aim start.launch.py debug:=true
        DeclareLaunchArgument(
            'debug',
            default_value='false',
            description='Set true to start foxglove bridge'
        ),
        # 下面三个默认 '__unset__'：不传就用 yaml 里的值（以前默认值会无条件覆盖 yaml）
        DeclareLaunchArgument(
            'crop_width',
            default_value=UNSET,
            description='Center crop width in pixels（不传则用 params.yaml）'
        ),
        DeclareLaunchArgument(
            'crop_height',
            default_value=UNSET,
            description='Center crop height in pixels（不传则用 params.yaml）'
        ),
        DeclareLaunchArgument(
            'infer_backend',
            default_value=UNSET,
            description='推理后端: auto / CPU / BPU / OpenVINO / DNN（不传则用 params.yaml；'
                        'RDK X5 用 BPU，x86 用 auto 或 OpenVINO）'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hik_camera_launch),
            # 图像话题用 sensor data QoS（best_effort）：1280x720 每帧 2.76MB，
            # reliable 传输会被接收端 ACK 流控拖死（实测发布 31fps 只送出 2fps）。
            # dart_aim 的订阅端用的就是 SensorDataQoS，两者兼容。
            launch_arguments={'use_sensor_data_qos': 'true'}.items()
        ),

        OpaqueFunction(function=_setup_dart_aim),

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('debug'))
        ),

        # 相机节点已直接发布 /image_raw/jpeg（约 100KB/帧），
        # 不再需要 image_transport republish 把 2.76MB 的 raw 转 JPEG。
    ])
