"""双相机双算法启动：长焦（模型）+ 短焦（HSV 色块）。

架构契约（已定死，不要随意改）：
  长焦相机  hik_camera        根命名空间  serial=DA6038614  -> /image_raw、/image_raw/jpeg、/camera_info
  短焦相机  hik_camera_wide   /wide        serial=DA6038615  -> /wide/image_raw、/wide/image_raw/jpeg、/wide/camera_info
  长焦算法  dart_aim_node     根命名空间  模型模式，独占 /dev/ttyACM0，tune tcp:8766，心跳 /dart_aim/heartbeat
  短焦算法  dart_aim_wide     根命名空间  HSV 色块，不开串口，tune tcp:8767，话题全部在 /wide/ 下

参数分层：
  长焦算法  沿用 start.launch.py：params.yaml -> profiles/<平台>.yaml -> $DART_CONFIG_DIR/params_runtime.yaml
  短焦算法  params.yaml / profile 顶层是 dart_aim_node:，对 dart_aim_wide 不匹配，
            所以用 python 读出来作为普通 dict 传入（dict 会被包成 /**，不受节点名限制），
            再叠加 config/dual/aim_wide.yaml（顶层 dart_aim_wide:），最后叠加 runtime 文件路径。
  相机      包内 camera_params.yaml -> $DART_CONFIG_DIR/camera_params_runtime.yaml
            -> （短焦额外）config/dual/camera_wide.yaml -> 末尾 dict（内部参数 + serial_number）
"""

import os
import platform

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _platform_profile(share_dir):
    """按 CPU 架构选平台 profile（V-42）：RDK X5 是 aarch64，NUC/开发机是 x86_64。

    与 start.launch.py 完全一致，保证长焦实例的分层行为不变。
    """
    machine = platform.machine().lower()
    name = 'board' if machine in ('aarch64', 'arm64') else 'x86'
    return os.path.join(share_dir, 'config', 'profiles', f'{name}.yaml'), name


def _runtime_file(filename):
    """$DART_CONFIG_DIR/<filename> 调参 SAVE 覆盖层：存在才返回路径，否则 None。"""
    config_dir = os.environ.get('DART_CONFIG_DIR', '')
    if not config_dir:
        return None
    path = os.path.join(config_dir, filename)
    return path if os.path.isfile(path) else None


def _load_ros_parameters(path, node_key):
    """读取 yaml 中 <node_key>.ros__parameters，返回普通 dict（失败/缺键返回空 dict）。

    只用于短焦算法：params.yaml 与平台 profile 的顶层键是 dart_aim_node，
    直接按文件路径传给 dart_aim_wide 不会匹配；转成 dict 后由 launch 包成 /** 生效。
    """
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
    except FileNotFoundError:
        print(f'[dual.launch] 警告: 参数文件不存在，跳过: {path}')
        return {}
    except yaml.YAMLError as exc:
        print(f'[dual.launch] 警告: 解析参数文件失败，跳过: {path} ({exc})')
        return {}
    section = data.get(node_key) or {}
    return dict(section.get('ros__parameters') or {})


def _overlay(path):
    """把可选覆盖层路径包成 launch 参数列表片段（None -> 空列表）。"""
    return [path] if path else []


def generate_launch_description():
    aim_share = get_package_share_directory('yq_dart_aim')
    camera_share = get_package_share_directory('hik_camera')

    # ── 算法参数文件 ──
    aim_params = os.path.join(aim_share, 'config', 'params.yaml')
    aim_profile, profile_name = _platform_profile(aim_share)
    aim_wide_diff = os.path.join(aim_share, 'config', 'dual', 'aim_wide.yaml')
    aim_runtime = _runtime_file('params_runtime.yaml')

    # ── 相机参数文件 ──
    camera_params = os.path.join(camera_share, 'config', 'camera_params.yaml')
    camera_wide_params = os.path.join(aim_share, 'config', 'dual', 'camera_wide.yaml')
    camera_runtime = _runtime_file('camera_params_runtime.yaml')
    tele_camera_info = 'package://hik_camera/config/camera_info.yaml'
    wide_camera_info = 'package://yq_dart_aim/config/dual/camera_info_wide.yaml'

    # 短焦算法基线：params.yaml + 平台 profile 的 dart_aim_node 段转成普通 dict。
    wide_base_params = _load_ros_parameters(aim_params, 'dart_aim_node')
    wide_base_params.update(_load_ros_parameters(aim_profile, 'dart_aim_node'))

    print(f'[dual.launch] 长焦算法分层: params.yaml -> profiles/{profile_name}.yaml'
          f' -> $DART_CONFIG_DIR/params_runtime.yaml')
    print('[dual.launch] 短焦算法分层: params.yaml/profile(dict) -> dual/aim_wide.yaml'
          ' -> $DART_CONFIG_DIR/params_runtime.yaml')
    print('[dual.launch] 相机串口默认: 长焦 DA6038614 / 短焦 DA6038615'
          '（可用 tele_serial:=... / wide_serial:=... 覆盖）')

    return LaunchDescription([
        DeclareLaunchArgument(
            'tele_serial',
            default_value='DA6038614',
            description='长焦相机序列号（默认 DA6038614）'
        ),
        DeclareLaunchArgument(
            'wide_serial',
            default_value='DA6038615',
            description='短焦相机序列号（默认 DA6038615）'
        ),
        # debug 默认关：板端比赛时不启 foxglove_bridge（会把全部话题镜像出去吃带宽）
        DeclareLaunchArgument(
            'debug',
            default_value='false',
            description='Set true to start foxglove bridge'
        ),
        # 与单相机 start.launch.py 保持一致：图像走 sensor data QoS（best_effort），
        # 否则 reliable 传输会被接收端 ACK 流控拖死。注意必须显式转 bool。
        DeclareLaunchArgument(
            'use_sensor_data_qos',
            default_value='true',
            description='发布图像用 sensor data QoS（best_effort）'
        ),

        # ==================== 长焦相机（根命名空间 /hik_camera）====================
        Node(
            package='hik_camera',
            executable='hik_camera_node',
            name='hik_camera',
            output='screen',
            emulate_tty=True,
            parameters=[
                camera_params,
                *_overlay(camera_runtime),
                {
                    'camera_info_url': tele_camera_info,
                    'use_sensor_data_qos': ParameterValue(
                        LaunchConfiguration('use_sensor_data_qos'), value_type=bool),
                    'serial_number': ParameterValue(
                        LaunchConfiguration('tele_serial'), value_type=str),
                },
            ],
        ),

        # ==================== 短焦相机（/wide/hik_camera_wide）====================
        # 相机节点内部用相对话题名，所以命名空间直接生效：
        # /wide/image_raw、/wide/image_raw/jpeg、/wide/camera_info。
        Node(
            package='hik_camera',
            executable='hik_camera_node',
            name='hik_camera_wide',
            namespace='wide',
            output='screen',
            emulate_tty=True,
            parameters=[
                camera_params,
                *_overlay(camera_runtime),
                camera_wide_params,
                {
                    'camera_info_url': wide_camera_info,
                    'use_sensor_data_qos': ParameterValue(
                        LaunchConfiguration('use_sensor_data_qos'), value_type=bool),
                    # 末尾 dict 覆盖 camera_wide.yaml 里留空的 serial_number
                    'serial_number': ParameterValue(
                        LaunchConfiguration('wide_serial'), value_type=str),
                },
            ],
        ),

        # ==================== 长焦算法（根命名空间 dart_aim_node）====================
        # 参数分层与 start.launch.py 完全一致；心跳 /dart_aim/heartbeat 保持不变（看门狗依赖）。
        Node(
            package='yq_dart_aim',
            executable='dart_aim_node',
            name='dart_aim_node',
            parameters=[
                aim_params,
                aim_profile,
                *_overlay(aim_runtime),
            ],
            output='screen',
        ),

        # ==================== 短焦算法（根命名空间 dart_aim_wide）====================
        # dart_aim_node.cpp 内部发布的话题都是绝对名，必须逐条 remap 到 /wide/ 下，
        # 否则会和长焦实例抢同名话题。订阅端图像话题由 aim_wide.yaml 直接指到 /wide/。
        Node(
            package='yq_dart_aim',
            executable='dart_aim_node',
            name='dart_aim_wide',
            parameters=[
                wide_base_params,
                aim_wide_diff,
                *_overlay(aim_runtime),
            ],
            remappings=[
                ('/dart_debug', '/wide/dart_debug'),
                ('/dart_debug/image_compressed', '/wide/dart_debug/image_compressed'),
                ('/dart_debug/mask_compressed', '/wide/dart_debug/mask_compressed'),
                ('/model_debug/image_compressed', '/wide/model_debug/image_compressed'),
                ('/serial', '/wide/serial'),
                ('/serial_debug', '/wide/serial_debug'),
                ('/dart_aim/heartbeat', '/wide/dart_aim/heartbeat'),
                ('/debug_record/image_compressed', '/wide/debug_record/image_compressed'),
                ('/debug_record/mask_compressed', '/wide/debug_record/mask_compressed'),
            ],
            output='screen',
        ),

        # debug 时额外起 foxglove，把两路相机/算法话题一起可视化
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('debug'))
        ),
    ])