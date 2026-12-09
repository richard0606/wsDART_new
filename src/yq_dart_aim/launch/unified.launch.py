"""双相机融合启动：两路相机 + 两路算法 + 融合节点（串口唯一所有者）。

架构契约见 docs/dual_fusion_contract.md，本文件不改变话题/参数约定：
  长焦相机  /tele/hik_camera  命名空间 tele  serial=DA6038614  -> /tele/image_raw、/tele/image_raw/jpeg
  短焦相机  hik_camera_wide   /wide        serial=DA6038615  -> /wide/image_raw、/wide/image_raw/jpeg
  长焦算法  dart_aim_node     根命名空间  发布 /tele/detection（use_serial=false）
  短焦算法  dart_aim_wide     根命名空间  发布 /wide/detection（use_serial=false）
  融合节点  dart_fusion_node  根命名空间  独占 /dev/ttyACM0，发布 /mcu_state、
            /fusion/status、/fusion/tx（TX 镜像，顺序 [send_err, aim_info, enemy, dart_id]）
  注意      /serial 继续留给长焦 aim 的 MCU 状态镜像，融合节点不使用该话题

参数分层（与 dual.launch.py 保持一致）：
  长焦相机  包内 camera_params.yaml -> $DART_CONFIG_DIR/camera_params_runtime.yaml -> 末尾 dict
  短焦相机  包内 camera_params.yaml -> $DART_CONFIG_DIR/camera_params_runtime.yaml
            -> config/dual/camera_wide.yaml -> 末尾 dict
  长焦算法  params.yaml -> profiles/<平台>.yaml -> $DART_CONFIG_DIR/params_runtime.yaml
            -> 末尾覆盖 dict（use_serial/detection_topic）
  短焦算法  params.yaml/profile 的 dart_aim_node 段转成普通 dict -> config/dual/aim_wide.yaml
            -> $DART_CONFIG_DIR/params_runtime.yaml -> 末尾覆盖 dict
  融合节点  config/fusion.yaml -> $DART_CONFIG_DIR/fusion_runtime.yaml（存在才叠加）
            -> 末尾 serial 覆盖 dict（与相机节点绑定同一个 launch 参数）

调试：debug:=true 才启动 foxglove_bridge，默认关闭，避免比赛时镜像全部话题吃带宽。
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
    """按 CPU 架构选平台 profile（与 start.launch.py / dual.launch.py 一致）。"""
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

    短焦算法节点的名字是 dart_aim_wide，而 params.yaml/profile 顶层键是 dart_aim_node，
    按文件路径传不会匹配；转成普通 dict 后 launch 会把它包成 /** 作用于当前节点。
    """
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
    except FileNotFoundError:
        print(f'[unified.launch] 警告: 参数文件不存在，跳过: {path}')
        return {}
    except yaml.YAMLError as exc:
        print(f'[unified.launch] 警告: 解析参数文件失败，跳过: {path} ({exc})')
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

    # ── 融合节点参数文件 ──
    fusion_params = os.path.join(aim_share, 'config', 'fusion.yaml')
    fusion_runtime = _runtime_file('fusion_runtime.yaml')

    # 短焦算法基线：params.yaml + 平台 profile 的 dart_aim_node 段转成普通 dict。
    wide_base_params = _load_ros_parameters(aim_params, 'dart_aim_node')
    wide_base_params.update(_load_ros_parameters(aim_profile, 'dart_aim_node'))

    # 两路算法都不碰串口：dart_fusion_node 是 /dev/ttyACM0 的唯一所有者。
    # detection_topic 用绝对名，保证融合节点订阅到契约规定的话题。
    tele_aim_override = {
        'use_serial': ParameterValue(False, value_type=bool),
        'detection_topic': '/tele/detection',
        'image_topic': '/tele/image_raw',
        'image_topic_compressed': '/tele/image_raw/jpeg',
        # 联动调参指向新 FQN（相机参数 GET/SET 与 SAVE 写回的目标）
        'camera_node': '/tele/hik_camera',
        # 本赛季绿色目标/基地小装甲不在模型类别：模型空帧时退到绿色 HSV，保长焦链路
        'hsv_fallback': True,
    }
    wide_aim_override = {
        'use_serial': ParameterValue(False, value_type=bool),
        'detection_topic': '/wide/detection',
    }

    # 相机节点图像走 sensor data QoS（best_effort），与 dual.launch.py 的默认行为一致。
    use_sensor_data_qos = ParameterValue(True, value_type=bool)

    print(f'[unified.launch] 长焦算法分层: params.yaml -> profiles/{profile_name}.yaml'
          f' -> $DART_CONFIG_DIR/params_runtime.yaml -> use_serial/detection_topic 覆盖')
    print('[unified.launch] 短焦算法分层: params.yaml/profile(dict) -> dual/aim_wide.yaml'
          ' -> $DART_CONFIG_DIR/params_runtime.yaml -> use_serial/detection_topic 覆盖')
    print('[unified.launch] 融合节点分层: config/fusion.yaml'
          ' -> $DART_CONFIG_DIR/fusion_runtime.yaml（存在才叠加）')
    print('[unified.launch] 相机串口默认: 长焦 DA6038614 / 短焦 DA6038615'
          '（可用 tele_serial:=... / wide_serial:=... 覆盖）')
    if fusion_runtime:
        print(f'[unified.launch] 检测到融合运行时覆盖层: {fusion_runtime}')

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
        # 辅助进程（两相机/短焦 aim/融合）钉 E 核：i7-1260P 0-7=4P核(HT)，8-15=8E核，
        # P 核留给长焦主回调与推理。改核列表直接改下方 prefix 字符串（置 '' 即禁用）。
        # 注意：launch 的 prefix 必须用字符串形式（列表形式会被拼接成单个 argv）。

        # ==================== 长焦相机（/tele/hik_camera）====================
        # 命名空间 tele：话题 /tele/image_raw、/tele/image_raw/jpeg、/tele/camera_info，
        # 与短焦 /wide/* 对称，foxglove 里一眼可辨。
        Node(
            package='hik_camera',
            executable='hik_camera_node',
            name='hik_camera',
            namespace='tele',
            prefix='taskset -c 8-15',
            output='screen',
            emulate_tty=True,
            parameters=[
                camera_params,
                *_overlay(camera_runtime),
                {
                    'camera_info_url': tele_camera_info,
                    'use_sensor_data_qos': use_sensor_data_qos,
                    'serial_number': ParameterValue(
                        LaunchConfiguration('tele_serial'), value_type=str),
                },
            ],
        ),

        # ==================== 短焦相机（/wide/hik_camera_wide）====================
        # 相机节点内部用相对话题名，命名空间自动生成 /wide/image_raw、/wide/image_raw/jpeg。
        Node(
            package='hik_camera',
            executable='hik_camera_node',
            name='hik_camera_wide',
            namespace='wide',
            prefix='taskset -c 8-15',
            output='screen',
            emulate_tty=True,
            parameters=[
                camera_params,
                *_overlay(camera_runtime),
                camera_wide_params,
                {
                    'camera_info_url': wide_camera_info,
                    'use_sensor_data_qos': use_sensor_data_qos,
                    # 末尾 dict 覆盖 camera_wide.yaml 里留空的 serial_number
                    'serial_number': ParameterValue(
                        LaunchConfiguration('wide_serial'), value_type=str),
                },
            ],
        ),

        # ==================== 长焦算法（根命名空间 dart_aim_node）====================
        # 参数分层与 dual.launch.py 相同，只把串口所有权交给融合节点。
        Node(
            package='yq_dart_aim',
            executable='dart_aim_node',
            name='dart_aim_node',
            parameters=[
                aim_params,
                aim_profile,
                *_overlay(aim_runtime),
                tele_aim_override,
            ],
            # 长焦 aim 的绝对名调试话题同样 remap 到 /tele/ 下，与短焦 /wide/ 对称
            remappings=[
                ('/dart_debug', '/tele/dart_debug'),
                ('/dart_debug/image_compressed', '/tele/dart_debug/image_compressed'),
                ('/dart_debug/mask_compressed', '/tele/dart_debug/mask_compressed'),
                ('/model_debug/image_compressed', '/tele/model_debug/image_compressed'),
                ('/serial', '/tele/serial'),
                ('/serial_debug', '/tele/serial_debug'),
                ('/dart_aim/heartbeat', '/tele/dart_aim/heartbeat'),
                ('/debug_record/image_compressed', '/tele/debug_record/image_compressed'),
                ('/debug_record/mask_compressed', '/tele/debug_record/mask_compressed'),
            ],
            output='screen',
        ),

        # ==================== 短焦算法（根命名空间 dart_aim_wide）====================
        # dart_aim_node.cpp 内部发布的话题都是绝对名，必须逐条 remap 到 /wide/ 下，
        # 否则会和长焦实例抢同名话题。此表与 dual.launch.py 保持一致。
        # 这里 remap 的是短焦 aim 的既有 /serial 状态镜像；融合 TX 镜像固定为
        # /fusion/tx，由 dart_fusion_node 自己发布，不经过这张表。
        Node(
            package='yq_dart_aim',
            executable='dart_aim_node',
            name='dart_aim_wide',
            prefix='taskset -c 8-15',
            parameters=[
                wide_base_params,
                aim_wide_diff,
                *_overlay(aim_runtime),
                wide_aim_override,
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

        # ==================== 融合与仲裁（串口唯一所有者）====================
        # 末尾 dict 把 launch 参数同步给融合节点的相机清点逻辑，避免只改相机不改清点。
        Node(
            package='yq_dart_aim',
            executable='dart_fusion_node',
            name='dart_fusion_node',
            prefix='taskset -c 8-15',
            parameters=[
                fusion_params,
                *_overlay(fusion_runtime),
                {
                    'tele_serial': ParameterValue(
                        LaunchConfiguration('tele_serial'), value_type=str),
                    'wide_serial': ParameterValue(
                        LaunchConfiguration('wide_serial'), value_type=str),
                },
            ],
            output='screen',
        ),

        # debug 时额外起 foxglove，把两路相机/算法/融合调试话题一起可视化
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('debug'))
        ),
    ])
