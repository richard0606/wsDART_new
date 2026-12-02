#!/usr/bin/env python3
"""双相机坐标映射标定：解 x_tele = k*x_wide + bx、y_tele = k*y_wide + by。

用法
----
  source /opt/ros/humble/setup.bash
  source install/setup.bash

  # 采集默认 60 对样本，只打印结果和 ros2 param set 命令
  python3 tools/calibrate_dual.py

  # 自定义样本数/时间对齐窗口
  python3 tools/calibrate_dual.py --samples 100 --max-dt-ms 50

  # 采集并把结果写入 $DART_CONFIG_DIR/fusion_runtime.yaml（保留已有其它键）
  python3 tools/calibrate_dual.py --write

  # 不连 ROS，用合成数据检查最小二乘实现
  python3 tools/calibrate_dual.py --self-test

采集要求
--------
  - 静止目标、两相机同时可见、光照充足。
  - 目标在采集过程中要在画面里换几个位置（尤其上下方向），每个位置稍停；
    只钉在一个点采 60 帧不会包含足够的几何变化，标定结果没有意义。
  - 脚本只接受 valid=true 的 DartDetection，并按两路 header.stamp 差 ≤50ms 配对。

输出
----
  - X 轴独立解：x_tele = k_x*x_wide + bx
  - Y 轴独立解：y_tele = k_y*y_wide + by
  - X/Y 共用 k 解：x_tele = k*x_wide + bx，y_tele = k*y_wide + by
  - 融合节点只有一个 wide_to_tele_scale，建议使用共用 k 解，脚本会给出
    ros2 param set /dart_fusion_node ... 命令和可选的 fusion_runtime.yaml 写入。
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import tempfile
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

import yaml

TELE_TOPIC = '/tele/detection'
WIDE_TOPIC = '/wide/detection'
DEFAULT_SAMPLES = 60
DEFAULT_MAX_DT_MS = 50.0
_EPS = 1e-12


@dataclass(frozen=True)
class Sample:
    """一路检测结果中用于标定的最小字段集合。"""

    stamp_ns: int
    x: float
    y: float


@dataclass(frozen=True)
class LinearFit:
    scale: float
    offset: float
    rms: float


@dataclass(frozen=True)
class SharedFit:
    scale: float
    offset_x: float
    offset_y: float
    rms_x: float
    rms_y: float
    rms_combined: float


# ================================================================= 纯函数：配对
def pair_samples(
    tele_samples: Sequence[Sample],
    wide_samples: Sequence[Sample],
    max_dt_ns: int,
) -> List[Tuple[Sample, Sample]]:
    """按时间戳最近原则做一对一配对，只保留 |dt| <= max_dt_ns 的组合。

    纯函数：不依赖 ROS，方便 --self-test 和以后单测。返回按长焦时间排序的
    (tele, wide) 列表。采用贪心最近匹配，输入通常每路 30fps、窗口 50ms，
    对静态标定足够稳健。
    """
    candidates: List[Tuple[int, int, int]] = []
    for ti, tele in enumerate(tele_samples):
        for wi, wide in enumerate(wide_samples):
            dt = abs(tele.stamp_ns - wide.stamp_ns)
            if dt <= max_dt_ns:
                candidates.append((dt, ti, wi))
    candidates.sort()

    used_tele = set()
    used_wide = set()
    pairs: List[Tuple[Sample, Sample]] = []
    for _, ti, wi in candidates:
        if ti in used_tele or wi in used_wide:
            continue
        used_tele.add(ti)
        used_wide.add(wi)
        pairs.append((tele_samples[ti], wide_samples[wi]))
    pairs.sort(key=lambda pair: pair[0].stamp_ns)
    return pairs


# ================================================================= 纯函数：拟合
def fit_scale_offset(xs: Sequence[float], ys: Sequence[float]) -> LinearFit:
    """最小二乘解 y = k*x + b，并返回残差 RMS。全是同一 x 时抛 ValueError。"""
    n = len(xs)
    if n != len(ys):
        raise ValueError('xs/ys 长度不一致')
    if n < 2:
        raise ValueError('至少需要 2 个样本')

    mean_x = sum(xs) / n
    mean_y = sum(ys) / n
    var_x = sum((x - mean_x) ** 2 for x in xs)
    if var_x <= _EPS:
        raise ValueError('x 没有变化，k 不可辨识')

    cov_xy = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys))
    scale = cov_xy / var_x
    offset = mean_y - scale * mean_x
    sse = sum((scale * x + offset - y) ** 2 for x, y in zip(xs, ys))
    return LinearFit(scale=scale, offset=offset, rms=math.sqrt(sse / n))


def fit_shared_scale(
    wide_xs: Sequence[float],
    tele_xs: Sequence[float],
    wide_ys: Sequence[float],
    tele_ys: Sequence[float],
) -> SharedFit:
    """X/Y 共用同一个 k、各自独立截距的最小二乘解。

    目标函数：
      Σ(k*xw + bx - xt)^2 + Σ(k*yw + by - yt)^2
    对每个轴先中心化消掉截距，得
      k = [Σ dxw*dxt + Σ dyw*dyt] / [Σ dxw^2 + Σ dyw^2]
    即使目标只沿铅垂线上下移动、图像 x 几乎不变，只要 y 有变化，共用 k 仍可
    由上下方向的缩放关系估计，再用 x 均值对齐求 bx。纯函数，不依赖 ROS。
    """
    n = len(wide_xs)
    if len(tele_xs) != n or len(wide_ys) != n or len(tele_ys) != n:
        raise ValueError('四个坐标序列长度不一致')
    if n < 2:
        raise ValueError('至少需要 2 个样本')

    mean_wx = sum(wide_xs) / n
    mean_tx = sum(tele_xs) / n
    mean_wy = sum(wide_ys) / n
    mean_ty = sum(tele_ys) / n

    num = sum((wx - mean_wx) * (tx - mean_tx)
              for wx, tx in zip(wide_xs, tele_xs))
    num += sum((wy - mean_wy) * (ty - mean_ty)
               for wy, ty in zip(wide_ys, tele_ys))
    den = sum((wx - mean_wx) ** 2 for wx in wide_xs)
    den += sum((wy - mean_wy) ** 2 for wy in wide_ys)
    if den <= _EPS:
        raise ValueError('两轴都没有几何变化，k 不可辨识')

    scale = num / den
    offset_x = mean_tx - scale * mean_wx
    offset_y = mean_ty - scale * mean_wy

    sse_x = sum((scale * wx + offset_x - tx) ** 2
                for wx, tx in zip(wide_xs, tele_xs))
    sse_y = sum((scale * wy + offset_y - ty) ** 2
                for wy, ty in zip(wide_ys, tele_ys))
    return SharedFit(
        scale=scale,
        offset_x=offset_x,
        offset_y=offset_y,
        rms_x=math.sqrt(sse_x / n),
        rms_y=math.sqrt(sse_y / n),
        rms_combined=math.sqrt((sse_x + sse_y) / (2 * n)),
    )


def solve_from_pairs(pairs: Sequence[Tuple[Sample, Sample]]):
    """把 (tele, wide) 配对转换成坐标序列并求三种解。

    返回 (fit_x, fit_y, shared, error_x, error_y)；某一路退化时对应 fit 为 None，
    原因放在 error_* 字符串里。共用 k 解失败则抛 ValueError。
    """
    wide_xs = [wide.x for _, wide in pairs]
    tele_xs = [tele.x for tele, _ in pairs]
    wide_ys = [wide.y for _, wide in pairs]
    tele_ys = [tele.y for tele, _ in pairs]

    fit_x: Optional[LinearFit] = None
    fit_y: Optional[LinearFit] = None
    error_x = ''
    error_y = ''
    try:
        fit_x = fit_scale_offset(wide_xs, tele_xs)
    except ValueError as exc:
        error_x = str(exc)
    try:
        fit_y = fit_scale_offset(wide_ys, tele_ys)
    except ValueError as exc:
        error_y = str(exc)

    shared = fit_shared_scale(wide_xs, tele_xs, wide_ys, tele_ys)
    return fit_x, fit_y, shared, error_x, error_y


# ================================================================= 运行时采集
class PairCollector:
    """增量接收两路 valid 检测，配对后保存；不依赖 rclpy，便于测试。"""

    def __init__(self, target_pairs: int, max_dt_ns: int, queue_limit: int = 300):
        self.target_pairs = target_pairs
        self.max_dt_ns = max_dt_ns
        self.queue_limit = queue_limit
        self.tele_unmatched: List[Sample] = []
        self.wide_unmatched: List[Sample] = []
        self.pairs: List[Tuple[Sample, Sample]] = []
        self.messages = {TELE_TOPIC: 0, WIDE_TOPIC: 0}
        self.invalid = {TELE_TOPIC: 0, WIDE_TOPIC: 0}

    @property
    def done(self) -> bool:
        return len(self.pairs) >= self.target_pairs

    def _trim(self):
        if len(self.tele_unmatched) > self.queue_limit:
            del self.tele_unmatched[:-self.queue_limit]
        if len(self.wide_unmatched) > self.queue_limit:
            del self.wide_unmatched[:-self.queue_limit]

    def _try_pair(self) -> Optional[Tuple[Sample, Sample]]:
        """新样本到达时找时间上最近的未配对对端，成功则同时移除两边。"""
        if not self.tele_unmatched or not self.wide_unmatched:
            return None
        best = None
        for ti, tele in enumerate(self.tele_unmatched):
            for wi, wide in enumerate(self.wide_unmatched):
                dt = abs(tele.stamp_ns - wide.stamp_ns)
                if dt <= self.max_dt_ns and (best is None or dt < best[0]):
                    best = (dt, ti, wi)
        if best is None:
            return None
        _, ti, wi = best
        tele = self.tele_unmatched.pop(ti)
        wide = self.wide_unmatched.pop(wi)
        pair = (tele, wide)
        self.pairs.append(pair)
        return pair

    def add(self, topic: str, sample: Optional[Sample]):
        """加入一条检测；sample=None 表示收到消息但 valid=false。"""
        self.messages[topic] = self.messages.get(topic, 0) + 1
        if sample is None:
            self.invalid[topic] = self.invalid.get(topic, 0) + 1
            return
        if topic == TELE_TOPIC:
            self.tele_unmatched.append(sample)
        elif topic == WIDE_TOPIC:
            self.wide_unmatched.append(sample)
        else:
            raise ValueError(f'未知话题: {topic}')
        self._trim()
        return self._try_pair()


def _sample_from_msg(msg) -> Optional[Sample]:
    """DartDetection -> Sample；invalid/时间戳为 0/坐标非法时返回 None。"""
    if not bool(msg.valid):
        return None
    stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
    if stamp_ns <= 0:
        return None
    x = float(msg.center_x)
    y = float(msg.center_y)
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    return Sample(stamp_ns=stamp_ns, x=x, y=y)


def _param_set_commands(shared: SharedFit) -> List[str]:
    return [
        f'ros2 param set /dart_fusion_node wide_to_tele_scale {shared.scale:.6f}',
        f'ros2 param set /dart_fusion_node wide_to_tele_offset_x {shared.offset_x:.6f}',
        f'ros2 param set /dart_fusion_node wide_to_tele_offset_y {shared.offset_y:.6f}',
        'ros2 param set /dart_fusion_node mapping_calibrated true',
    ]


def write_runtime_config(path: str, shared: SharedFit) -> None:
    """写 fusion_runtime.yaml，保留文件里已有的其它顶层键/参数键。"""
    data = {}
    if os.path.isfile(path):
        with open(path, 'r', encoding='utf-8') as handle:
            loaded = yaml.safe_load(handle)
        if loaded is not None and not isinstance(loaded, dict):
            raise ValueError(f'{path} 顶层不是字典，拒绝覆盖')
        data = loaded or {}

    node = data.setdefault('dart_fusion_node', {})
    if not isinstance(node, dict):
        raise ValueError(f'{path} 的 dart_fusion_node 不是字典，拒绝覆盖')
    params = node.setdefault('ros__parameters', {})
    if not isinstance(params, dict):
        raise ValueError(f'{path} 的 dart_fusion_node.ros__parameters 不是字典，拒绝覆盖')

    params.update({
        'wide_to_tele_scale': float(shared.scale),
        'wide_to_tele_offset_x': float(shared.offset_x),
        'wide_to_tele_offset_y': float(shared.offset_y),
        'mapping_calibrated': True,
    })

    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix='.fusion_runtime.', suffix='.yaml', dir=directory)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as handle:
            yaml.safe_dump(data, handle, allow_unicode=True, sort_keys=False)
        os.replace(tmp_path, path)
    except Exception:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise


def _print_report(pairs: Sequence[Tuple[Sample, Sample]],
                  fit_x: Optional[LinearFit], fit_y: Optional[LinearFit],
                  shared: SharedFit, error_x: str, error_y: str) -> None:
    print('')
    print(f'配对样本数: {len(pairs)}')
    print('')
    if fit_x is not None:
        print(f'X 轴独立解: k_x={fit_x.scale:.6f}  bx={fit_x.offset:.6f}'
              f'  RMS={fit_x.rms:.3f} px')
    else:
        print(f'X 轴独立解: 不可辨识（{error_x}）')
    if fit_y is not None:
        print(f'Y 轴独立解: k_y={fit_y.scale:.6f}  by={fit_y.offset:.6f}'
              f'  RMS={fit_y.rms:.3f} px')
    else:
        print(f'Y 轴独立解: 不可辨识（{error_y}）')

    print(f'X/Y 共用 k: k={shared.scale:.6f}  bx={shared.offset_x:.6f}'
          f'  by={shared.offset_y:.6f}')
    print(f'残差 RMS: X={shared.rms_x:.3f} px  Y={shared.rms_y:.3f} px'
          f'  合并={shared.rms_combined:.3f} px')
    print('')
    print('建议参数（融合节点只有一个 scale，采用上面的共用 k 解）：')
    print(f'  wide_to_tele_scale: {shared.scale:.6f}')
    print(f'  wide_to_tele_offset_x: {shared.offset_x:.6f}')
    print(f'  wide_to_tele_offset_y: {shared.offset_y:.6f}')
    print('  mapping_calibrated: true')
    print('')
    print('现成命令：')
    for command in _param_set_commands(shared):
        print(f'  {command}')


def _run_collection(args) -> int:
    try:
        import rclpy
        from rclpy.node import Node
        from yq_dart_aim.msg import DartDetection
    except ImportError as exc:
        print(f'[calibrate] 无法导入 ROS/消息: {exc}', file=sys.stderr)
        print('[calibrate] 请先完成 colcon build 并 source install/setup.bash；'
              'DartDetection 由 A 代理创建。', file=sys.stderr)
        return 2

    node = None
    collector = PairCollector(
        target_pairs=args.samples,
        max_dt_ns=int(round(args.max_dt_ms * 1_000_000)),
    )

    def make_callback(topic: str):
        def callback(msg):
            pair = collector.add(topic, _sample_from_msg(msg))
            if pair is not None and len(collector.pairs) % 10 == 0:
                print(f'[calibrate] 已配对 {len(collector.pairs)}/{args.samples}')
        return callback

    try:
        rclpy.init()
        node = Node('calibrate_dual')
        node.create_subscription(DartDetection, TELE_TOPIC,
                                 make_callback(TELE_TOPIC), 10)
        node.create_subscription(DartDetection, WIDE_TOPIC,
                                 make_callback(WIDE_TOPIC), 10)
        print(f'[calibrate] 订阅 {TELE_TOPIC} + {WIDE_TOPIC}，'
              f'目标 {args.samples} 对，时间窗 ≤{args.max_dt_ms:.0f}ms')
        print('[calibrate] 静止目标、两相机同时可见、光照充足；Ctrl+C 可提前结束')

        while rclpy.ok() and not collector.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        print('\n[calibrate] 收到 Ctrl+C，使用已收集样本')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    pairs = sorted(collector.pairs, key=lambda pair: pair[0].stamp_ns)
    print('')
    print(f'[calibrate] 收包统计: {TELE_TOPIC}={collector.messages[TELE_TOPIC]}'
          f'（invalid {collector.invalid[TELE_TOPIC]}），'
          f'{WIDE_TOPIC}={collector.messages[WIDE_TOPIC]}'
          f'（invalid {collector.invalid[WIDE_TOPIC]}）')

    if len(pairs) < 2:
        print('[calibrate] 有效配对不足 2 对，无法拟合。检查两路 Detection 是否都在发布、'
              '目标是否同时可见且 valid=true。', file=sys.stderr)
        return 1
    if len(pairs) < args.samples:
        print(f'[calibrate] 警告: 只收集到 {len(pairs)}/{args.samples} 对，'
              '样本偏少时结果可能不稳。')

    try:
        fit_x, fit_y, shared, error_x, error_y = solve_from_pairs(pairs)
    except ValueError as exc:
        print(f'[calibrate] 拟合失败: {exc}', file=sys.stderr)
        return 1
    _print_report(pairs, fit_x, fit_y, shared, error_x, error_y)

    if args.write:
        config_dir = args.config_dir or os.environ.get('DART_CONFIG_DIR', '')
        if not config_dir:
            print('[calibrate] --write 需要 $DART_CONFIG_DIR 或 --config-dir',
                  file=sys.stderr)
            return 2
        path = os.path.join(config_dir, 'fusion_runtime.yaml')
        try:
            write_runtime_config(path, shared)
        except (OSError, ValueError, yaml.YAMLError) as exc:
            print(f'[calibrate] 写入 {path} 失败: {exc}', file=sys.stderr)
            return 1
        print('')
        print(f'[calibrate] 已写入: {path}')
        print('[calibrate] 新值在下次启动 unified.launch.py 时生效；'
              '运行中可先执行上面的 ros2 param set 命令。')

    return 0


# ================================================================= 自测
def _assert_close(name: str, got: float, want: float, tol: float) -> None:
    if abs(got - want) > tol:
        raise AssertionError(f'{name}: got {got:.9f}, want {want:.9f} ± {tol}')


def run_self_test() -> int:
    """内置合成数据自测，不导入 rclpy/DartDetection。"""
    # 1) 单轴最小二乘：稀疏 + 轻微噪声
    true_k = 1.8
    true_b = -7.5
    xs = [-120.0, -60.0, 0.0, 45.0, 110.0, 180.0]
    noise_y = [0.2, -0.4, 0.1, 0.3, -0.2, 0.0]
    ys = [true_k * x + true_b + e for x, e in zip(xs, noise_y)]
    fit = fit_scale_offset(xs, ys)
    _assert_close('fit.scale', fit.scale, true_k, 5e-3)
    _assert_close('fit.offset', fit.offset, true_b, 0.8)
    if not (0.0 <= fit.rms < 1.0):
        raise AssertionError(f'fit.rms 异常: {fit.rms}')

    # 2) X/Y 共用 k、分开截距：x 不动只有 y 动也必须能解出 k
    shared_k = 2.25
    shared_bx = 3.0
    shared_by = -18.0
    wx = [10.0] * 5
    tx = [shared_k * x + shared_bx for x in wx]
    wy = [-100.0, -50.0, 0.0, 70.0, 140.0]
    ty = [shared_k * y + shared_by for y in wy]
    shared = fit_shared_scale(wx, tx, wy, ty)
    _assert_close('shared.scale', shared.scale, shared_k, 1e-9)
    _assert_close('shared.offset_x', shared.offset_x, shared_bx, 1e-9)
    _assert_close('shared.offset_y', shared.offset_y, shared_by, 1e-9)
    if shared.rms_combined > 1e-9:
        raise AssertionError(f'无噪声共用解残差应接近 0: {shared.rms_combined}')

    # 3) 时间配对：50ms 内取最近，超窗不配
    tele = [Sample(1_000_000_000, 1.0, 2.0),
            Sample(2_000_000_000, 3.0, 4.0)]
    wide = [Sample(1_020_000_000, 1.0, 2.0),     # 与 tele[0] 差 20ms，赢
            Sample(1_045_000_000, 9.0, 9.0),     # 与 tele[0] 差 45ms
            Sample(2_080_000_000, 3.0, 4.0)]     # 超 50ms，不配
    pairs = pair_samples(tele, wide, 50_000_000)
    if len(pairs) != 1 or pairs[0][1].x != 1.0:
        raise AssertionError(f'pair_samples 结果错误: {pairs}')

    # 4) 增量采集器：invalid 丢弃、跨话题配对、达到目标后 done
    collector = PairCollector(target_pairs=2, max_dt_ns=50_000_000)
    if collector.add(TELE_TOPIC, None) is not None:
        raise AssertionError('invalid 样本不应配对')
    if collector.add(TELE_TOPIC, tele[0]) is not None:
        raise AssertionError('只有单路时不应配对')
    got_pair = collector.add(WIDE_TOPIC, wide[0])
    if got_pair is None or len(collector.pairs) != 1:
        raise AssertionError('增量采集器未产生第一对')
    collector.add(TELE_TOPIC, tele[0])
    collector.add(WIDE_TOPIC, wide[0])
    if not collector.done or len(collector.pairs) != 2:
        raise AssertionError('增量采集器未达到目标样本数')

    # 5) --write 保留已有其它键
    with tempfile.TemporaryDirectory() as directory:
        path = os.path.join(directory, 'fusion_runtime.yaml')
        with open(path, 'w', encoding='utf-8') as handle:
            yaml.safe_dump({
                'other_node': {'ros__parameters': {'keep': 7}},
                'dart_fusion_node': {'ros__parameters': {'p_err': 9.0}},
            }, handle, allow_unicode=True)
        write_runtime_config(path, shared)
        with open(path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle)
        params = data['dart_fusion_node']['ros__parameters']
        if data['other_node']['ros__parameters']['keep'] != 7 or params['p_err'] != 9.0:
            raise AssertionError('write_runtime_config 未保留已有键')
        _assert_close('written.scale', params['wide_to_tele_scale'], shared_k, 1e-9)
        if params['mapping_calibrated'] is not True:
            raise AssertionError('mapping_calibrated 未写成 true')

    print('[self-test] OK: 单轴拟合、共用 k 拟合、时间配对、增量采集、runtime 合并写入')
    return 0


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='双相机 tele/wide 坐标映射标定（解 x_tele=k*x_wide+bx、'
                    'y_tele=k*y_wide+by）',
    )
    parser.add_argument('--samples', type=int, default=DEFAULT_SAMPLES,
                        help=f'目标配对样本数（默认 {DEFAULT_SAMPLES}）')
    parser.add_argument('--max-dt-ms', type=float, default=DEFAULT_MAX_DT_MS,
                        help=f'两路 stamp 最大允许差，毫秒（默认 {DEFAULT_MAX_DT_MS:g}）')
    parser.add_argument('--write', action='store_true',
                        help='把建议参数写入 $DART_CONFIG_DIR/fusion_runtime.yaml')
    parser.add_argument('--config-dir', default='',
                        help='覆盖 $DART_CONFIG_DIR（配合 --write）')
    parser.add_argument('--self-test', action='store_true',
                        help='用合成数据自测最小二乘/配对/写入，不连 ROS')
    return parser


def main(argv: Optional[Iterable[str]] = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(list(argv) if argv is not None else None)
    if args.samples < 2:
        parser.error('--samples 至少为 2')
    if args.max_dt_ms <= 0:
        parser.error('--max-dt-ms 必须大于 0')
    if args.self_test:
        return run_self_test()
    return _run_collection(args)


if __name__ == '__main__':
    sys.exit(main())
