#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""双相机飞镖视觉 · 一键体检工具（rclpy，只读，不改任何参数）。

用法
----
  source /opt/ros/humble/setup.bash
  source install/setup.bash

  # 直接体检（默认等 /fusion/status、/mcu_state 各 3 秒；检测帧率固定采样 2 秒）
  python3 tools/dart_status.py

  # 机器可读，方便贴给队友或存档
  python3 tools/dart_status.py --json

  # 服务刚重启、DDS 发现慢时，多等一会儿
  python3 tools/dart_status.py --timeout 5

  # 不连 ROS，只检查建议生成逻辑
  python3 tools/dart_status.py --self-test

说明
----
  - 本脚本只订阅，不发布、不 set 参数、不重启服务。
  - 没 source 环境时会尝试自动 source /opt/ros/humble 和工作区 install/setup.bash；
    自动失败时按上面的命令手动 source 即可。
  - 采样超时不会崩：缺什么就显示“未收到（可能服务没起）”。
  - 场景式排查和调参方法见 docs/调试指南.md。
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import shlex
import socket
import subprocess
import sys
import time
from datetime import datetime
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

DEFAULT_TIMEOUT = 3.0
DETECTION_WINDOW = 2.0
FPS_OK = 45.0
FPS_WARN = 30.0
SERIAL_DEVICE = "/dev/ttyACM0"
ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

MODE_TEXT = {
    "DUAL_FUSED": "双相机融合中",
    "SINGLE_TELE": "只有长焦有效，正在用长焦单路跟踪",
    "SINGLE_WIDE": "只有短焦有效，正在用短焦单路跟踪；映射未标定时精度会打折",
    "COASTING": "刚丢目标，正在用上次位置兜底（≤500ms，aim_information=0）",
    "NO_DATA": "没有有效目标，暂不下发",
}

TRACKING_MODES = {"DUAL_FUSED", "SINGLE_TELE", "SINGLE_WIDE"}


# =====================================================================
# 纯函数区：建议生成 / 帧率判断（--self-test 不依赖 ROS）
# =====================================================================
def _as_float(value: Any) -> Optional[float]:
    """把消息字段安全转成 float；拿不到就返回 None。"""
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def fps_grade(fps: Optional[float]) -> Tuple[str, str]:
    """返回 (等级, 人话说明)。等级：missing/ok/low/bad。"""
    if fps is None:
        return "missing", "未收到（可能服务没起）"
    if fps >= FPS_OK:
        return "ok", f"{fps:.1f} fps，接近 60fps，正常"
    if fps >= FPS_WARN:
        return "low", f"{fps:.1f} fps，偏低；先查 Foxglove 是否订了 raw 图、曝光/USB 带宽"
    return "bad", f"{fps:.1f} fps，明显偏低；先查相机出流、曝光时间和网络带宽"


def build_suggestions(facts: Mapping[str, Any]) -> List[str]:
    """根据体检事实生成“下一步建议”。

    纯函数：不读文件、不访问 ROS、不依赖时间，方便自测和以后单测。
    事实字段见 flatten_facts()，缺字段时按“不知道”处理，不会抛异常。
    """
    suggestions: List[str] = []

    def add(text: str) -> None:
        if text not in suggestions:
            suggestions.append(text)

    mode = str(facts.get("mode") or "").upper()

    if int(facts.get("force_hint_max", -1)) >= 0:
        add("⚠ debug_force_hint 覆盖生效中（现场验证用）：MCU 闭环生产前必须设回 -1"
            "（ros2 param set /dart_aim_node debug_force_hint -1，短焦同理），"
            "否则视觉不听下位机目标指令。")
    aim = _as_float(facts.get("aim_information"))
    locked = aim is not None and aim >= 0.5
    status_received = bool(facts.get("status_received"))
    serial_ok = facts.get("device_exists") is True
    mcu_topic = bool(facts.get("mcu_topic_received"))
    mcu_fresh = facts.get("mcu_fresh") is True
    mcu_ok = mcu_topic and mcu_fresh
    rm_state = str(facts.get("rm_service_state") or "unknown")
    lidar_state = str(facts.get("lidar_service_state") or "unknown")
    cameras = facts.get("cameras_present")
    tele_count = facts.get("tele_count")
    wide_count = facts.get("wide_count")
    tele_fps = _as_float(facts.get("tele_fps"))
    wide_fps = _as_float(facts.get("wide_fps"))

    # 最要紧：已经锁定但下位机没接，现场最容易在这里白等。
    send_err = _as_float(facts.get("send_err"))
    lock_hold_ok = (send_err is None) or abs(send_err) < 0.05
    if locked:
        if not lock_hold_ok:
            add("已经锁定但 send_err 不为 0：锁定期间应该下发保持指令 0，先确认融合节点版本/参数，别急着发射。")
        if not serial_ok:
            add("已经锁定但没看到 /dev/ttyACM0：把 MCU 串口接上并确认下位机供电，接上后才能真的发射。")
        elif not mcu_ok:
            add("已经锁定且串口在，但 MCU 没回包：查 USB 线/下位机供电，确认 /mcu_state.fresh 变成 true 才能发射。")
        elif lock_hold_ok:
            add("已经锁定，串口和下位机都在线：可以发射。")
    elif not serial_ok:
        add("没看到 /dev/ttyACM0：看图/调参可以先继续，但发射前要把 MCU 串口接上，并确认 /mcu_state.fresh=true。")
    elif not mcu_ok:
        add("串口在但 MCU 没回包：看图/调参可以先继续，发射前要查线/供电，确认 /mcu_state.fresh=true。")

    if rm_state != "active":
        if status_received:
            add("rm.service 不是 active，但已经收到 /fusion/status：你可能是在手动 ros2 launch 调试；正式跑服务时记得 sudo systemctl start rm.service。")
        else:
            add("视觉服务没在跑：先 sudo systemctl start rm.service；还起不来就看 journalctl -u rm.service -n 100 --no-pager。")

    if not status_received:
        add("没收到 /fusion/status：确认用的是 unified.launch.py，并 ros2 node list | grep dart_fusion。")

    if cameras == 0:
        add("0 台相机：先查 USB 供电/线材，拔插后 lsusb 看相机是否枚举；USB 口带不动就换独立供电 Hub。")
    elif cameras == 1:
        add("只看到 1 台相机：单相机能跑，但融合会退化；只剩一台时按单相机 HSV 主用（默认短焦角色），先查另一台的 USB/序列号。")
    elif cameras is None and status_received:
        add("状态里没读到相机数：确认 /fusion/status 是当前融合版本，必要时重启 rm.service。")

    if mode == "NO_DATA":
        add("NO_DATA：先看镜头有没有被挡/遮挡、目标在不在视野里、曝光是否正常；再看两路 detection 的 valid 是否为 true。")
    elif mode == "COASTING":
        add("COASTING：刚丢目标，500ms 内兜底是正常的；持续这样就按 NO_DATA 查遮挡、目标是否还在视野。")

    if facts.get("mapping_calibrated") is False:
        add("映射还没标定：双相机目前会长焦主用、宽焦只当备份。静止目标两路同见时跑 python3 tools/calibrate_dual.py --write（细节见 docs/调试指南.md）。")

    if status_received and not locked and mode in TRACKING_MODES:
        add("还在追踪没锁定：再等它收敛；一直不进锁可以适当调大 lock_enter_px（进入容差），或调小 aim_relax_after_ms 让它更早进放宽段。")

    low_lanes: List[str] = []
    if tele_count and tele_fps is not None and tele_fps < FPS_OK:
        low_lanes.append(f"长焦 {tele_fps:.1f}fps")
    if wide_count and wide_fps is not None and wide_fps < FPS_OK:
        low_lanes.append(f"短焦 {wide_fps:.1f}fps")
    if low_lanes:
        add("帧率偏低（" + "、".join(low_lanes) + "）：先别在 Foxglove 订 /tele/image_raw 和 /wide/image_raw 原图；再查曝光时间、USB 带宽和 CPU/GPU 占用。")

    if status_received and (tele_count == 0 or wide_count == 0):
        add("有一路检测没收到：用 ros2 node list 确认 dart_aim_node / dart_aim_wide 都在，并检查对应相机 JPEG 话题有没有出流。")

    if lidar_state != "active":
        add("dart_lidar.service 没在运行（或正在重启）：MID360 没接时循环重启属预期，接上后会自动恢复；如果接了还反复重启，查 ~/ws_livox/lidar_logs/。")

    if not suggestions:
        add("关键项都正常：服务在跑、两路有帧、融合有数据、下位机在线。可以上场了。")

    return suggestions


def flatten_facts(result: Mapping[str, Any]) -> Dict[str, Any]:
    """把嵌套的体检结果压成建议生成器好用的扁平字段。"""
    services = result.get("services") or {}
    cameras = result.get("cameras") or {}
    detection = result.get("detection") or {}
    fusion = result.get("fusion") or {}
    mcu = result.get("mcu") or {}
    tele = detection.get("tele") or {}
    wide = detection.get("wide") or {}
    rm = services.get("rm.service") or {}
    lidar = services.get("dart_lidar.service") or {}

    return {
        "rm_service_state": rm.get("state"),
        "force_hint_max": max(
            [v for v in (result.get("force_hints") or {}).values() if isinstance(v, int)],
            default=-1,
        ),
        "lidar_service_state": lidar.get("state"),
        "status_received": bool(fusion.get("received")),
        "cameras_present": cameras.get("present"),
        "tele_fresh": cameras.get("tele_fresh"),
        "wide_fresh": cameras.get("wide_fresh"),
        "mode": fusion.get("mode"),
        "mapping_calibrated": fusion.get("mapping_calibrated"),
        "aim_information": fusion.get("aim_information"),
        "send_err": fusion.get("send_err"),
        "detail": fusion.get("detail"),
        "tele_count": tele.get("received"),
        "tele_fps": tele.get("fps"),
        "wide_count": wide.get("received"),
        "wide_fps": wide.get("fps"),
        "device_exists": mcu.get("device_exists"),
        "mcu_topic_received": mcu.get("topic_received"),
        "mcu_fresh": mcu.get("fresh"),
    }


# =====================================================================
# 环境 / 服务 / 硬件探测
# =====================================================================
def _bootstrap_ros_if_possible() -> None:
    """没 source 环境时自动 source 后重跑；失败则安静返回，后面给友好提示。"""
    if os.environ.get("_DART_STATUS_BOOTSTRAPPED") == "1":
        return

    try:
        import rclpy  # noqa: F401
        from yq_dart_aim.msg import DartDetection  # noqa: F401
        return
    except Exception:
        pass

    ros_setup = "/opt/ros/humble/setup.bash"
    ws_setup = os.path.join(ROOT_DIR, "install", "setup.bash")
    if not (os.path.isfile(ros_setup) and os.path.isfile(ws_setup)):
        return

    env = dict(os.environ)
    env["_DART_STATUS_BOOTSTRAPPED"] = "1"
    cmd = (
        f"source {shlex.quote(ros_setup)} && "
        f"source {shlex.quote(ws_setup)} && "
        f"exec {shlex.quote(sys.executable)} {shlex.quote(os.path.abspath(__file__))}"
        + "".join(f" {shlex.quote(arg)}" for arg in sys.argv[1:])
    )
    print("[dart_status] 检测到还没 source ROS 环境，自动 source 后重跑……", file=sys.stderr)
    os.execvpe("bash", ["bash", "-c", cmd], env)


def probe_service(name: str, timeout: float) -> Dict[str, Any]:
    """调 systemctl is-active；超时/没装 systemctl 都返回可读状态，不抛异常。"""
    try:
        proc = subprocess.run(
            ["systemctl", "is-active", name],
            capture_output=True,
            text=True,
            timeout=max(0.5, timeout),
        )
        state = (proc.stdout or proc.stderr or "").strip() or "unknown"
        return {"state": state, "ok": state == "active"}
    except subprocess.TimeoutExpired:
        return {"state": "timeout", "ok": False, "error": "systemctl 超时"}
    except FileNotFoundError:
        return {"state": "unknown", "ok": False, "error": "找不到 systemctl"}
    except Exception as exc:  # 权限/别的系统问题也不让体检崩
        return {"state": "unknown", "ok": False, "error": str(exc)}


def probe_force_hints(timeout: float) -> Dict[str, Any]:
    """读两路 aim 的 debug_force_hint；>=0 表示现场调试覆盖生效（生产应为 -1）。"""
    out: Dict[str, Any] = {}
    for node in ("/dart_aim_node", "/dart_aim_wide"):
        val = None
        try:
            proc = subprocess.run(
                ["ros2", "param", "get", node, "debug_force_hint"],
                capture_output=True, text=True, timeout=timeout,
            )
            for line in proc.stdout.splitlines():
                if "value is:" in line:
                    try:
                        val = int(line.split("value is:")[-1].strip())
                    except ValueError:
                        val = None
        except (subprocess.TimeoutExpired, OSError):
            val = None
        out[node] = val
    return out


def probe_devices() -> Dict[str, Any]:
    acm_ports = sorted(glob.glob("/dev/ttyACM*"))
    exists = os.path.exists(SERIAL_DEVICE)
    return {
        "device": SERIAL_DEVICE,
        "device_exists": exists,
        "acm_ports": acm_ports,
    }


# =====================================================================
# ROS 采样
# =====================================================================
def _collect_live(timeout: float) -> Dict[str, Any]:
    import rclpy
    from rclpy.node import Node
    from yq_dart_aim.msg import DartDetection, DartFusionStatus, McuState

    class Collector(Node):
        def __init__(self) -> None:
            super().__init__("dart_status_probe")
            self.status: Optional[Dict[str, Any]] = None
            self.mcu: Optional[Dict[str, Any]] = None
            self.tele_count = 0
            self.tele_valid = 0
            self.wide_count = 0
            self.wide_valid = 0
            self.sample_start = time.monotonic()

            self.create_subscription(DartFusionStatus, "/fusion/status", self._on_status, 10)
            self.create_subscription(McuState, "/mcu_state", self._on_mcu, 10)
            self.create_subscription(DartDetection, "/tele/detection", self._on_tele, 20)
            self.create_subscription(DartDetection, "/wide/detection", self._on_wide, 20)

        def _in_window(self) -> bool:
            return (time.monotonic() - self.sample_start) <= DETECTION_WINDOW

        def _on_status(self, msg: DartFusionStatus) -> None:
            self.status = {
                "mode": str(msg.mode),
                "cameras_present": int(msg.cameras_present),
                "tele_fresh": bool(msg.tele_fresh),
                "wide_fresh": bool(msg.wide_fresh),
                "mapping_calibrated": bool(msg.mapping_calibrated),
                "fused_x": float(msg.fused_x),
                "fused_y": float(msg.fused_y),
                "send_err": float(msg.send_err),
                "aim_information": float(msg.aim_information),
                "pos_std": float(msg.pos_std),
                "innovation_tele": float(msg.innovation_tele),
                "innovation_wide": float(msg.innovation_wide),
                "detail": str(msg.detail),
            }

        def _on_mcu(self, msg: McuState) -> None:
            self.mcu = {
                "fresh": bool(msg.fresh),
                "enemy": int(msg.enemy),
                "dart_id": int(msg.dart_id),
                "encoder_angle": float(msg.encoder_angle),
            }

        def _on_tele(self, msg: DartDetection) -> None:
            if self._in_window():
                self.tele_count += 1
                if bool(msg.valid):
                    self.tele_valid += 1

        def _on_wide(self, msg: DartDetection) -> None:
            if self._in_window():
                self.wide_count += 1
                if bool(msg.valid):
                    self.wide_valid += 1

    rclpy.init(args=[])
    node = Collector()
    start = time.monotonic()
    node.sample_start = start
    deadline = start + max(float(timeout), DETECTION_WINDOW)

    try:
        while rclpy.ok() and time.monotonic() < deadline:
            now = time.monotonic()
            detection_done = (now - start) >= DETECTION_WINDOW
            status_ready = node.status is not None or now >= start + timeout
            mcu_ready = node.mcu is not None or now >= start + timeout
            if detection_done and status_ready and mcu_ready:
                break
            remaining = max(0.0, deadline - now)
            rclpy.spin_once(node, timeout_sec=min(0.05, remaining))
    finally:
        node.destroy_node()
        rclpy.shutdown()

    def lane(count: int, valid: int) -> Dict[str, Any]:
        return {
            "received": count,
            "valid": valid,
            "fps": (count / DETECTION_WINDOW) if count else None,
            "valid_ratio": (valid / count) if count else None,
        }

    fusion: Dict[str, Any] = {"received": node.status is not None}
    if node.status is not None:
        fusion.update(node.status)

    mcu_state: Dict[str, Any] = {"topic_received": node.mcu is not None}
    if node.mcu is not None:
        mcu_state.update(node.mcu)

    return {
        "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "host": socket.gethostname(),
        "ros_distro": os.environ.get("ROS_DISTRO", ""),
        "services": {
            "rm.service": probe_service("rm.service", min(timeout, 2.0)),
            "dart_lidar.service": probe_service("dart_lidar.service", min(timeout, 2.0)),
        },
        "force_hints": probe_force_hints(min(timeout, 2.0)),
        "cameras": {
            "present": fusion.get("cameras_present"),
            "tele_fresh": fusion.get("tele_fresh"),
            "wide_fresh": fusion.get("wide_fresh"),
        },
        "detection": {
            "window_s": DETECTION_WINDOW,
            "tele": lane(node.tele_count, node.tele_valid),
            "wide": lane(node.wide_count, node.wide_valid),
        },
        "fusion": fusion,
        "mcu": {**mcu_state, **probe_devices()},
    }


# =====================================================================
# 人话报告
# =====================================================================
def _mark(ok: bool) -> str:
    return "✓" if ok else "✗"


def _fmt_send_err(value: Any) -> str:
    number = _as_float(value)
    return "未收到" if number is None else f"{number:.1f}"


def _service_line(name: str, info: Mapping[str, Any]) -> str:
    state = str(info.get("state") or "unknown")
    ok = bool(info.get("ok"))
    if state == "active":
        explain = "在跑"
    elif state in {"timeout", "unknown"}:
        explain = "查不到状态（systemctl 超时/无权限），先手动 systemctl status"
    elif name == "dart_lidar.service":
        if state in {"activating", "deactivating"}:
            explain = "正在重试启动；MID360 没接时循环重启属预期"
        else:
            explain = "没在跑；MID360 离线时循环重启属预期"
    elif state in {"activating", "deactivating"}:
        explain = "正在启动/重启，稍等一下再看"
    else:
        explain = "没在跑；若你是手动 ros2 launch 调试可忽略，正式部署要看 journalctl"
    return f"  {_mark(ok)} {name:<22} {state}（{explain}）"


def _fresh_line(label: str, fresh: Any) -> str:
    if fresh is None:
        return f"  ✗ {label:<22} 未收到（可能服务没起）"
    if bool(fresh):
        return f"  ✓ {label:<22} 最近有有效帧"
    return f"  ✗ {label:<22} 最近 300ms 没有有效目标（可能被挡、没识别到或不在视野）"


def _fps_line(label: str, lane: Mapping[str, Any]) -> str:
    count = int(lane.get("received") or 0)
    fps = _as_float(lane.get("fps"))
    if count == 0:
        return f"  ✗ {label:<22} 未收到（可能服务没起）"
    grade, text = fps_grade(fps)
    ok = grade == "ok"
    ratio = _as_float(lane.get("valid_ratio"))
    extra = f"，有效帧 {ratio:.0%}" if ratio is not None else ""
    return f"  {_mark(ok)} {label:<22} {text}{extra}"


def _mode_line(fusion: Mapping[str, Any]) -> List[str]:
    if not fusion.get("received"):
        return ["  ✗ 融合模式              未收到（可能服务没起）"]
    mode = str(fusion.get("mode") or "UNKNOWN").upper()
    text = MODE_TEXT.get(mode, "未知模式，先看 /fusion/status.detail")
    ok = mode in TRACKING_MODES
    lines = [f"  {_mark(ok)} 融合模式               {mode}（{text}）"]
    detail = str(fusion.get("detail") or "").strip()
    if detail:
        lines.append(f"       细节：{detail}")
    return lines


def _lock_line(fusion: Mapping[str, Any]) -> str:
    if not fusion.get("received"):
        return "  ✗ 锁定状态              未收到（可能服务没起）"
    mode = str(fusion.get("mode") or "").upper()
    aim = _as_float(fusion.get("aim_information"))
    send_err = _fmt_send_err(fusion.get("send_err"))
    if aim is not None and aim >= 0.5:
        err_value = _as_float(fusion.get("send_err"))
        if err_value is not None and abs(err_value) >= 0.05:
            return (
                f"  ✗ 锁定状态              已锁定（aim_information=1）但 send_err={err_value:.1f} 不为 0；"
                "锁定时应为保持指令 0，先确认融合节点版本/参数"
            )
        return (
            f"  ✓ 锁定状态              已锁定（aim_information=1）；"
            f"下发误差 {send_err} 是正常的，锁定期间恒为 0，下位机原地保持"
        )
    if mode in TRACKING_MODES:
        return f"  ✗ 锁定状态              追踪中（aim_information=0），还没给发射许可"
    if mode == "COASTING":
        return "  ✗ 锁定状态              COASTING 中未锁定；短暂丢帧只解锁、不重置跟踪计时"
    if mode == "NO_DATA":
        return "  ✗ 锁定状态              未锁定：当前没有有效目标"
    return f"  ✗ 锁定状态              未锁定（aim_information={_fmt_send_err(aim)}）"


def _mcu_line(mcu: Mapping[str, Any]) -> str:
    exists = bool(mcu.get("device_exists"))
    ports = mcu.get("acm_ports") or []
    topic_received = bool(mcu.get("topic_received"))
    fresh = mcu.get("fresh") is True
    if exists:
        device_text = f"{SERIAL_DEVICE} 在位"
    else:
        device_text = f"没看到 {SERIAL_DEVICE}"
        if ports:
            device_text += f"（现有 {', '.join(str(p) for p in ports)}，检查 usart_port）"
    if topic_received:
        if fresh and exists:
            fresh_text = "/mcu_state fresh=true"
        elif fresh and not exists:
            fresh_text = "/mcu_state fresh=true（但串口设备不在，检查 usart_port 或设备是否换了名字）"
        elif exists:
            fresh_text = "/mcu_state fresh=false（串口在，但下位机没回包）"
        else:
            fresh_text = "/mcu_state fresh=false（没有串口设备，下位机自然没回包）"
    else:
        fresh_text = "/mcu_state 未收到（可能服务没起）"
    ok = exists and topic_received and fresh
    extra = ""
    if topic_received:
        extra = (
            f"；enemy={mcu.get('enemy')} dart_id={mcu.get('dart_id')}"
            f" angle={mcu.get('encoder_angle')}"
        )
    return f"  {_mark(ok)} 下位机连接            {device_text}，{fresh_text}{extra}"


def render_report(result: Mapping[str, Any]) -> str:
    services = result.get("services") or {}
    cameras = result.get("cameras") or {}
    detection = result.get("detection") or {}
    fusion = result.get("fusion") or {}
    mcu = result.get("mcu") or {}
    suggestions = result.get("suggestions") or []

    lines: List[str] = []
    lines.append("=" * 58)
    lines.append(" 双相机飞镖 · 一键体检")
    lines.append("=" * 58)
    lines.append(f"时间：{result.get('timestamp', '')}    主机：{result.get('host', '')}")
    if result.get("ros_distro"):
        lines.append(f"ROS：{result.get('ros_distro')}")
    lines.append("")

    lines.append("【服务】")
    lines.append(_service_line("rm.service", services.get("rm.service") or {}))
    lines.append(_service_line("dart_lidar.service", services.get("dart_lidar.service") or {}))
    lines.append("")

    lines.append("【相机】")
    present = cameras.get("present")
    if present == 2:
        lines.append("  ✓ 相机清点               2 台都在，双相机链路完整")
    elif present == 1:
        lines.append("  ✗ 相机清点               只看到 1 台；单相机能跑，但融合会退化，只剩一台时按 HSV 主用")
    elif present == 0:
        lines.append("  ✗ 相机清点               0 台；先查 USB 供电/线材，拔插后看是否重新枚举")
    else:
        lines.append("  ✗ 相机清点               未收到（可能服务没起）")
    lines.append(_fresh_line("长焦 fresh", cameras.get("tele_fresh")))
    lines.append(_fresh_line("短焦 fresh", cameras.get("wide_fresh")))
    lines.append("")

    lines.append("【帧率】（采样 2 秒）")
    lines.append(_fps_line("长焦 /tele/detection", detection.get("tele") or {}))
    lines.append(_fps_line("短焦 /wide/detection", detection.get("wide") or {}))
    lines.append("")

    lines.append("【融合 / 瞄准】")
    lines.extend(_mode_line(fusion))
    lines.append(_lock_line(fusion))
    lines.append("")

    lines.append("【下位机】")
    lines.append(_mcu_line(mcu))
    lines.append("")

    lines.append("【下一步建议】")
    if suggestions:
        for idx, item in enumerate(suggestions, 1):
            lines.append(f"  {idx}. {item}")
    else:
        lines.append("  暂无建议。")
    lines.append("")
    lines.append("提示：场景式排查看 docs/调试指南.md；机器可读加 --json。")
    return "\n".join(lines)


# =====================================================================
# 自测
# =====================================================================
def _run_self_test() -> int:
    base: Dict[str, Any] = {
        "status_received": True,
        "rm_service_state": "active",
        "lidar_service_state": "active",
        "cameras_present": 2,
        "tele_fresh": True,
        "wide_fresh": True,
        "mode": "DUAL_FUSED",
        "mapping_calibrated": True,
        "aim_information": 0.0,
        "send_err": 0.0,
        "detail": "",
        "tele_count": 120,
        "tele_fps": 60.0,
        "wide_count": 120,
        "wide_fps": 60.0,
        "device_exists": True,
        "mcu_topic_received": True,
        "mcu_fresh": True,
    }

    cases = [
        ("无相机 → 查 USB 供电", {**base, "cameras_present": 0, "mode": "NO_DATA"}, ["USB 供电"]),
        ("NO_DATA → 查遮挡/视野", {**base, "mode": "NO_DATA"}, ["遮挡", "视野"]),
        ("追踪中 → 等收敛/调容差", {**base, "mode": "DUAL_FUSED"}, ["收敛", "容差"]),
        (
            "已锁定但没串口 → 接上才能发射",
            {**base, "aim_information": 1.0, "device_exists": False,
             "mcu_topic_received": False, "mcu_fresh": False},
            ["接上", "发射"],
        ),
        (
            "已锁定但 send_err 非 0 → 先别发射",
            {**base, "aim_information": 1.0, "send_err": 123.0},
            ["send_err", "别急着发射"],
        ),
        ("映射未标定 → calibrate_dual.py", {**base, "mapping_calibrated": False}, ["calibrate_dual.py"]),
        (
            "未锁定且没串口 → 发射前接上",
            {**base, "device_exists": False, "mcu_topic_received": False, "mcu_fresh": False},
            ["/dev/ttyACM0", "发射前"],
        ),
        ("雷达离线 → MID360 属预期", {**base, "lidar_service_state": "inactive"}, ["MID360", "预期"]),
        ("全部正常且已锁定 → 可以发射", {**base, "aim_information": 1.0}, ["可以发射"]),
    ]

    print("dart_status 纯函数自测")
    failures = 0
    for idx, (name, facts, expected) in enumerate(cases, 1):
        text = "\n".join(build_suggestions(facts))
        missing = [word for word in expected if word not in text]
        if missing:
            failures += 1
            print(f"  [{idx}/{len(cases)}] ✗ {name}：缺少关键词 {missing}")
            print(f"        实际建议：{text}")
        else:
            print(f"  [{idx}/{len(cases)}] ✓ {name}")

    fps_checks = [
        (None, "missing"),
        (60.0, "ok"),
        (40.0, "low"),
        (12.0, "bad"),
    ]
    for fps, want in fps_checks:
        got, _ = fps_grade(fps)
        if got != want:
            failures += 1
            print(f"  [fps] ✗ fps={fps} 期望 {want}，实际 {got}")
        else:
            print(f"  [fps] ✓ fps={fps} → {got}")

    total = len(cases) + len(fps_checks)
    if failures:
        print(f"自测失败：{failures} 项不通过（共 {total} 项）")
        return 1
    print(f"自测通过：{total}/{total} 项")
    return 0


# =====================================================================
# 入口
# =====================================================================
def _parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="双相机飞镖视觉一键体检：服务、相机、帧率、融合模式、锁定、MCU。",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "示例：\n"
            "  python3 tools/dart_status.py\n"
            "  python3 tools/dart_status.py --json\n"
            "  python3 tools/dart_status.py --timeout 5\n"
            "  python3 tools/dart_status.py --self-test\n"
        ),
    )
    parser.add_argument(
        "--timeout", type=float, default=DEFAULT_TIMEOUT,
        help=f"等 /fusion/status、/mcu_state 首帧的秒数（默认 {DEFAULT_TIMEOUT:g}）；帧率固定采样 2 秒",
    )
    parser.add_argument("--json", action="store_true", help="输出机器可读 JSON")
    parser.add_argument("--self-test", action="store_true", help="只测纯函数建议逻辑，不连 ROS")
    args = parser.parse_args(argv)
    if args.timeout <= 0:
        parser.error("--timeout 必须大于 0")
    return args


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _parse_args(argv)
    if args.self_test:
        return _run_self_test()

    _bootstrap_ros_if_possible()

    try:
        result = _collect_live(args.timeout)
    except Exception as exc:
        message = (
            "连不上 ROS2 或消息类型不可用。先执行：\n"
            "  source /opt/ros/humble/setup.bash\n"
            "  source install/setup.bash\n"
            f"原始错误：{type(exc).__name__}: {exc}"
        )
        if args.json:
            print(json.dumps({"error": message}, ensure_ascii=False, indent=2))
        else:
            print("✗ 体检没跑起来")
            print(message)
        return 2

    result["suggestions"] = build_suggestions(flatten_facts(result))

    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        print(render_report(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
