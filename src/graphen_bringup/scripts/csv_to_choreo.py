#!/usr/bin/env python3
"""
把逐幀的關節角度 CSV 轉成編舞腳本（*.choreo.yaml），交給 PlayChoreo 試播或 choreo_publish 發佈.

  csv_to_choreo <輸入.csv> <輸出.choreo.yaml> [--fps 30] ...                  # 對著執行中的 bringup
  csv_to_choreo <輸入.csv> <輸出.choreo.yaml> --urdf <展開後的 URDF> [--fps 30] ...  # 離線

模型與上限的來源：
  - 預設連到執行中的 bringup：URDF 讀 /robot_description（跟著啟動時的 robot:=），速度上限讀
    switch_group_controller 實際的參數（use_hands:=true 時已含手部），和播放時的檢查完全一致
  - --urdf：離線轉換，URDF 用指定的檔案，速度上限讀 controllers.yaml / hands.yaml
    （機器人端的設定不同時，以 --controllers / --velocity-scale / --rate 指定）

CSV 格式：第一列為欄位名稱，每列一幀，角度單位 rad。欄位名稱是 URDF 的 joint 名稱時才使用，
其他欄位（Frame、root_* 等）忽略並列在報告中；有 Frame 欄位時以它換算時間，否則用列的順序。

轉換規則（為什麼這樣做寫在各函式的註解）：
  - 超出 URDF 位置限位的角度截到限位上，報告列出截掉的 joint 與原始範圍
  - 每個 joint 只在數值改變的幀放 keyframe（--mode ramp，預設：階梯狀的資料變成連續的折線；
    --mode step：另外在每段停留的最後一幀放 keyframe，保留停留，只把跳動拉成限速移動）
  - 兩個 keyframe 間的速度超過上限時拉長那一段時間，讓它以上限 × --speed-margin 移動。
    所有 joint 共用同一條時間軸一起拉長，CSV 中同一幀的姿態在編舞中仍是同一個時刻
  - 速度上限 = min(URDF velocity × choreo.velocity_limit_scale, choreo.max_steps × planner_rate)，
    與 controller 播放前的檢查相同
  - 第一個 keyframe 放在 --lead-in 秒，從播放當下的位置以 --lead-in-interp 走過去

只讀取 topic 與參數、寫出腳本檔，不會讓機器人動作。回傳值：0 成功、1 失敗、2 用法錯誤。
"""

import argparse
import csv
import fnmatch
import math
import os
import sys
import xml.etree.ElementTree as ET

import yaml

# 各插值的峰值速度係數：峰值速度 = |Δ| / T × 係數（與 graphen_choreographer 的 interpolation.hpp 相同）
PEAK_FACTOR = {'linear': 1.0, 'cubic': 1.5, 'quintic': 1.875}
CONTROLLER_KEY = 'switch_group_controller'
# 未設定時與 controller 相同的預設值
DEFAULT_PLANNER_RATE = 100.0
DEFAULT_VELOCITY_SCALE = 1.0


def default_config(name: str):
    """已安裝的 graphen_bringup 中的設定檔；找不到時回傳 None（需要用參數指定）."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('graphen_bringup'), 'config', name)
    except Exception:  # noqa: BLE001  沒有 source 工作區時 ament_index 會丟各種例外
        return None
    return path if os.path.isfile(path) else None


def fetch_from_bringup(controller: str, timeout: float):
    """從執行中的 bringup 讀 URDF 與 controller 的參數，回傳 (URDF 文字, 參數 dict).

    /robot_description 是 robot_state_publisher 以 transient local 發布的，訂閱後立即收到
    啟動時（robot:=）展開的 URDF。參數一個一個讀：沒寫在設定檔的參數未宣告，和其他參數一起
    要求時整個要求會失敗。讀不到的參數不放進 dict，由呼叫端套用與 controller 相同的預設值。
    """
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('csv_to_choreo')
    try:
        received = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, '/robot_description',
                                 lambda msg: received.append(msg.data), qos)
        client = node.create_client(GetParameters, f'{controller}/get_parameters')
        if not client.wait_for_service(timeout_sec=timeout):
            raise ValueError(f'{controller}/get_parameters is not available: is bringup running '
                             '(same ROS_DOMAIN_ID)? Use --urdf to convert offline.')
        params = {}
        for name in ['planner_rate', 'command_interfaces', 'planner_max_steps',
                     'choreo.velocity_limit_scale', 'choreo.max_steps']:
            future = client.call_async(GetParameters.Request(names=[name]))
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            response = future.result() if future.done() else None
            if response is None:
                raise ValueError(f'{controller}: no answer when reading {name}')
            if response.values:
                value = parameter_value_to_python(response.values[0])
                if value is not None:
                    params[name] = value
        deadline = node.get_clock().now().nanoseconds + int(timeout * 1e9)
        while not received and node.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not received:
            raise ValueError('/robot_description was not received: is robot_state_publisher '
                             'running? Use --urdf to convert offline.')
        return received[0], params
    finally:
        node.destroy_node()
        rclpy.shutdown()


def load_urdf_limits(urdf_xml: str) -> dict:
    """URDF 中每個 joint 的 (lower, upper, velocity)；沒有的值為 None."""
    limits = {}
    # 只取 <robot> 的直接子元素：<ros2_control> 裡也有同名的 <joint>（沒有 <limit>）
    for joint in ET.fromstring(urdf_xml).findall('joint'):
        if joint.get('type') == 'fixed':
            continue
        limit = joint.find('limit')

        def value(key, limit=limit):
            text = limit.get(key) if limit is not None else None
            return float(text) if text is not None else None

        lower, upper, velocity = value('lower'), value('upper'), value('velocity')
        if joint.get('type') == 'continuous':
            lower = upper = None
        limits[joint.get('name')] = (lower, upper, velocity if velocity and velocity > 0 else None)
    return limits


def speed_settings(params: dict, source: str):
    """從 controller 的參數（扁平的 name → 值）取 planner_rate、velocity_limit_scale 與各 joint 的 max_steps.

    max_steps 的順序對應 command_interfaces（<子群組>/<joint>）；沒寫 choreo.max_steps 時
    controller 用 planner_max_steps，這裡也一樣。
    """
    rate = float(params.get('planner_rate', DEFAULT_PLANNER_RATE))
    scale = float(params.get('choreo.velocity_limit_scale', DEFAULT_VELOCITY_SCALE))
    steps = list(params.get('choreo.max_steps') or params.get('planner_max_steps') or [])
    interfaces = list(params.get('command_interfaces') or [])
    if steps and len(steps) != len(interfaces):
        raise ValueError(f'{source}: {len(steps)} max_steps for '
                         f'{len(interfaces)} command_interfaces')
    max_steps = {name.split('/')[-1]: float(step) for name, step in zip(interfaces, steps)}
    return rate, scale, max_steps


def load_speed_settings(controllers_path: str, hands_path):
    """離線：從 controllers.yaml 讀速度上限的設定（見 speed_settings）.

    手部關節不在本體的 command_interfaces 中，use_hands:=true 時 launch 以 hands.yaml 的
    hands.max_step 補上，所以這裡也用它。
    """
    with open(controllers_path) as stream:
        params = (yaml.safe_load(stream) or {}).get(CONTROLLER_KEY, {}).get('ros__parameters', {})
    choreo = params.get('choreo') or {}
    flat = {key: params[key] for key in ['planner_rate', 'command_interfaces', 'planner_max_steps']
            if key in params}
    flat.update({f'choreo.{key}': choreo[key] for key in ['velocity_limit_scale', 'max_steps']
                 if key in choreo})
    rate, scale, max_steps = speed_settings(flat, controllers_path)
    if hands_path:
        with open(hands_path) as stream:
            hands = yaml.safe_load(stream) or {}
        hand_step = (hands.get('hands') or {}).get('max_step')
        for group in (hands.get('hands') or {}).get('groups') or []:
            for joint in ((hands.get(group) or {}).get('ros__parameters') or {}).get(
                    'input_interfaces') or []:
                if hand_step is not None:
                    max_steps.setdefault(joint, float(hand_step))
    return rate, scale, max_steps


def read_csv(path: str):
    """回傳 (欄位名稱, 幀編號, 各欄位的數值陣列)."""
    with open(path, newline='') as stream:
        rows = [row for row in csv.reader(stream) if row and any(cell.strip() for cell in row)]
    if len(rows) < 2:
        raise ValueError(f'{path}: needs a header row and at least one frame')
    header = [name.strip() for name in rows[0]]
    data = []
    for line, row in enumerate(rows[1:], start=2):
        if len(row) != len(header):
            raise ValueError(f'{path}:{line}: {len(row)} values for {len(header)} columns')
        try:
            data.append([float(cell) for cell in row])
        except ValueError as error:
            raise ValueError(f'{path}:{line}: {error}') from None
    columns = {name: [row[i] for row in data] for i, name in enumerate(header)}
    frame_key = next((name for name in header if name.lower() == 'frame'), None)
    frames = columns[frame_key] if frame_key else list(range(len(data)))
    if any(b <= a for a, b in zip(frames, frames[1:])):
        raise ValueError(f'{path}: frame numbers must be strictly increasing')
    return header, frames, columns


def key_indices(values, mode: str, tolerance: float):
    """一個 joint 放 keyframe 的列索引.

    動畫軟體以「步進」匯出時，CSV 會是階梯狀：同一個值停留幾幀再跳到下一個值。
    ramp 只取每段的起點，相鄰起點間以插值連起來，跳動變成連續的移動（看起來像原本想要的動作）；
    step 另外取每段的終點，停留照原樣保留，只有跳動那一幀會被拉成限速移動。
    最後一列一定放 keyframe，讓編舞的長度與 CSV 相同。
    """
    starts = [0] + [i for i in range(1, len(values))
                    if abs(values[i] - values[i - 1]) > tolerance]
    indices = set(starts)
    if mode == 'step':
        indices.update(i - 1 for i in starts[1:])
    if len(starts) > 1 or len(values) == 1:
        indices.add(len(values) - 1)
    return sorted(indices)


def retime(times, segments):
    """拉長時間軸，讓每一段都不超過速度上限.

    times：所有 joint 的 keyframe 時刻聯集（原始秒數，遞增）。
    segments：(起點索引, 終點索引, 需要的最短時間)，索引指向 times。
    一段跨過的每個區間以同一個倍率拉長。拉長只會讓其他段的時間變長，不會讓已滿足的段變成
    不滿足，所以依序處理一遍就全部滿足。回傳新的時刻（從 0 開始）與被拉長的段數。
    """
    durations = [b - a for a, b in zip(times, times[1:])]
    stretched = 0
    for start, end, needed in segments:
        current = sum(durations[start:end])
        if needed > current * (1.0 + 1e-12):
            factor = needed / current
            for k in range(start, end):
                durations[k] *= factor
            stretched += 1
    result = [0.0]
    for duration in durations:
        result.append(result[-1] + duration)
    return result, stretched


def format_number(value: float) -> str:
    # repr 可以完整還原 float：截到限位的值寫出去後仍在限位內
    text = repr(float(value))
    return '0.0' if text == '-0.0' else text


def main() -> int:
    parser = argparse.ArgumentParser(
        description='Convert a per-frame joint angle CSV into a choreography script.')
    parser.add_argument('csv', help='input CSV (header = joint names, one frame per row, rad)')
    parser.add_argument('output', help="output *.choreo.yaml ('-' for stdout)")
    parser.add_argument('--urdf',
                        help='convert offline with this expanded URDF (xacro <file> robot:=<robot> '
                             '> out.urdf); default: read the running bringup')
    parser.add_argument('--controller', default='/switch_group_controller',
                        help='controller node to read the limits from (default '
                             '/switch_group_controller; not with --urdf)')
    parser.add_argument('--timeout', type=float, default=5.0,
                        help='seconds to wait for the running bringup (default 5)')
    parser.add_argument('--fps', type=float, default=30.0, help='CSV frame rate (default 30)')
    parser.add_argument('--controllers', default=default_config('controllers.yaml'),
                        help='with --urdf: controllers.yaml for planner_rate / '
                             'choreo.velocity_limit_scale / choreo.max_steps '
                             '(default: installed graphen_bringup)')
    parser.add_argument('--hands-config', default=default_config('hands.yaml'),
                        help='with --urdf: hands.yaml for the hand max_step '
                             '(default: installed graphen_bringup)')
    parser.add_argument('--rate', type=float, help='override planner_rate (Hz)')
    parser.add_argument('--velocity-scale', type=float,
                        help='override choreo.velocity_limit_scale')
    parser.add_argument('--speed-margin', type=float, default=0.95,
                        help='move at most this fraction of the speed limit (default 0.95)')
    parser.add_argument('--mode', choices=['ramp', 'step'], default='ramp',
                        help='ramp: keyframes where a value changes (default); '
                             'step: also keep each hold until its last frame')
    parser.add_argument('--interp', choices=sorted(PEAK_FACTOR), default='linear',
                        help='interpolation between CSV keyframes (default linear)')
    parser.add_argument('--lead-in', type=float, default=3.0,
                        help='time to reach the first frame from the current pose, s (default 3)')
    parser.add_argument('--lead-in-interp', choices=sorted(PEAK_FACTOR), default='quintic',
                        help='interpolation of the lead-in (default quintic)')
    parser.add_argument('--exclude', action='append', default=[], metavar='PATTERN',
                        help="drop joints matching this pattern (repeatable), e.g. 'left_*'")
    parser.add_argument('--tolerance', type=float, default=1e-6,
                        help='smallest change treated as a new value, rad (default 1e-6)')
    parser.add_argument('--non-interruptible', action='store_true',
                        help='write interruptible: false')
    # 允許 --ros-args（例如 -r __node:=...）；rclpy 只在對著執行中的 bringup 時才需要
    argv = sys.argv[1:]
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    args = parser.parse_args(argv)

    if args.fps <= 0 or args.lead_in <= 0 or not 0 < args.speed_margin <= 1:
        print('--fps and --lead-in must be > 0, --speed-margin in (0, 1]', file=sys.stderr)
        return 2
    if args.urdf and not args.controllers:
        print('controllers.yaml not found: source the workspace or pass --controllers',
              file=sys.stderr)
        return 2

    try:
        header, frames, columns = read_csv(args.csv)
        if args.urdf:
            with open(args.urdf) as stream:
                urdf_xml = stream.read()
            rate, scale, max_steps = load_speed_settings(args.controllers, args.hands_config)
            source = f'{args.urdf} + {args.controllers}'
        else:
            urdf_xml, params = fetch_from_bringup(args.controller, args.timeout)
            rate, scale, max_steps = speed_settings(params, args.controller)
            source = f'running bringup (/robot_description + {args.controller})'
        limits = load_urdf_limits(urdf_xml)
    except (OSError, ValueError, ET.ParseError, yaml.YAMLError) as error:
        print(error, file=sys.stderr)
        return 1
    rate = args.rate if args.rate else rate
    scale = args.velocity_scale if args.velocity_scale else scale

    ignored = [name for name in header if name not in limits]
    excluded = [name for name in header if name in limits
                and any(fnmatch.fnmatchcase(name, pattern) for pattern in args.exclude)]
    joints = [name for name in header if name in limits and name not in excluded]
    if not joints:
        print('No CSV column is a joint of the URDF.', file=sys.stderr)
        return 1

    report = [f'limits from {source}: planner_rate {rate:g} Hz, velocity_limit_scale {scale:g}']
    if ignored:
        report.append(f'ignored columns (not URDF joints): {", ".join(ignored)}')
    if excluded:
        report.append(f'excluded joints: {", ".join(excluded)}')

    # 1. 截到位置限位
    for name in joints:
        lower, upper, _ = limits[name]
        values = columns[name]
        low, high = min(values), max(values)
        clamped = [min(max(v, lower if lower is not None else -math.inf),
                       upper if upper is not None else math.inf) for v in values]
        changed = sum(1 for a, b in zip(values, clamped) if a != b)
        if changed:
            report.append(f'clamped {name}: range [{low:+.4f}, {high:+.4f}] -> limits '
                          f'[{lower}, {upper}], {changed} of {len(values)} frames')
        columns[name] = clamped

    # 2. 速度上限（rad/s）
    caps = {}
    unlimited = []
    for name in joints:
        candidates = []
        if limits[name][2] is not None:
            candidates.append(limits[name][2] * scale)
        if name in max_steps:
            candidates.append(max_steps[name] * rate)
        if not candidates:
            unlimited.append(name)
        caps[name] = min(candidates) * args.speed_margin if candidates else math.inf
    if unlimited:
        report.append(f'no speed limit known (not retimed): {", ".join(unlimited)}')
    not_commanded = [name for name in joints if name not in max_steps]
    if not_commanded:
        report.append('not in command_interfaces (playback is rejected unless they are '
                      f'commanded, e.g. use_hands:=true): {", ".join(not_commanded)}')

    # 3. keyframe 與時間軸
    keys = {name: key_indices(columns[name], args.mode, args.tolerance) for name in joints}
    union = sorted(set().union(*keys.values()))
    position = {index: k for k, index in enumerate(union)}
    original = [(frames[i] - frames[0]) / args.fps for i in union]
    factor = PEAK_FACTOR[args.interp]
    segments = []
    for name in joints:
        values = columns[name]
        for a, b in zip(keys[name], keys[name][1:]):
            delta = abs(values[b] - values[a])
            if delta > 0 and math.isfinite(caps[name]):
                segments.append((position[a], position[b], factor * delta / caps[name]))
    if len(union) > 1:
        times, stretched = retime(original, segments)
    else:
        times, stretched = [0.0], 0

    # 4. 輸出：同一組 keyframe 幀的 joint 合成一條軌道，依 CSV 欄位順序
    groups = {}
    for name in joints:
        groups.setdefault(tuple(keys[name]), []).append(name)
    used_names = set()
    out = [f'# generated by csv_to_choreo from {os.path.basename(args.csv)}',
           f'# fps {args.fps:g}, mode {args.mode}, interp {args.interp}, speed limit = '
           f'min(URDF velocity x {scale:g}, max_steps x {rate:g} Hz) x {args.speed_margin:g}',
           'version: 1', f'default_interp: {args.interp}']
    if args.non_interruptible:
        out.append('interruptible: false')
    out.append('tracks:')
    for indices, names in groups.items():
        base = names[0].lower() if len(names) == 1 else (
            'static' if len(indices) == 1 else f'{names[0].lower()}_group')
        track = base
        suffix = 2
        while track in used_names:
            track = f'{base}_{suffix}'
            suffix += 1
        used_names.add(track)
        out.append(f'  {track}:')
        out.append(f'    joints: [{", ".join(names)}]')
        out.append('    keyframes:')
        for n, index in enumerate(indices):
            t = args.lead_in + times[position[index]]
            positions = ', '.join(f'{name}: {format_number(columns[name][index])}'
                                  for name in names)
            interp = f', interp: {args.lead_in_interp}' if n == 0 else ''
            out.append(f'      - {{t: {t:.6f}{interp}, positions: {{{positions}}}}}')
    text = '\n'.join(out) + '\n'

    if args.output == '-':
        sys.stdout.write(text)
    else:
        with open(args.output, 'w') as stream:
            stream.write(text)

    duration_in = original[-1] if original else 0.0
    duration_out = times[-1] if times else 0.0
    report.append(f'{len(frames)} frames at {args.fps:g} fps = {duration_in:.2f} s; '
                  f'{len(joints)} joints in {len(groups)} tracks, '
                  f'{sum(len(k) for k in keys.values())} keyframes')
    report.append(f'retimed {stretched} of {len(segments)} moving segments: '
                  f'{duration_in:.2f} s -> {duration_out:.2f} s '
                  f'(+ {args.lead_in:g} s lead-in)')
    for line in report:
        print(line, file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
