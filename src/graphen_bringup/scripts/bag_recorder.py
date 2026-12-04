#!/usr/bin/env python3
"""
以 bool 參數切換的 rosbag 錄製（rqt_reconfigure / ros2 param set 可在執行中切換）.

  ros2 launch graphen_bringup bag_recorder.launch.py
  ros2 param set /bag_recorder recording true     # 開始錄製（每次產生一個新的 bag）
  ros2 param set /bag_recorder recording false    # 結束錄製

Humble 的 ros2 bag record 沒有對外的 pause / resume service，所以每次 true 時啟動一個
`ros2 bag record` 子行程、false 時對它送 SIGINT（rosbag2 收到後會寫完 metadata 再結束）。
bag 存在 <output_dir>/<prefix>_<YYYYmmdd_HHMMSS>。

參數（設定檔 config/bag_recorder.yaml）：
  recording     (bool)   錄製開關
  topics        (string) 要錄的 topic，以空白、逗號或分號分隔；在開始錄製時讀取，錄製中修改要重新開始才生效
  output_dir    (string) bag 的上層目錄（支援 ~），不存在時自動建立
  prefix        (string) bag 目錄名稱的前綴
  extra_args    (string) 額外傳給 ros2 bag record 的參數（例如 "--max-bag-duration 600"）
  stop_timeout  (double) 送出 SIGINT 後等待結束的秒數，超過時強制結束（bag 可能不完整）
"""

import datetime
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter

# 子行程狀態的檢查週期（s）：偵測錄製意外結束、等待 SIGINT 後結束
_POLL_PERIOD = 0.5


class BagRecorder(Node):

    def __init__(self):
        super().__init__('bag_recorder')
        # 參數值來自設定檔；這裡的預設值只讓參數在 rqt_reconfigure 中一定存在
        self.declare_parameter('recording', False, ParameterDescriptor(
            description='Start (true) / stop (false) recording a new bag'))
        self.declare_parameter('topics', '', ParameterDescriptor(
            description='Topics to record, separated by spaces, commas or semicolons; '
                        'read when a recording starts'))
        self.declare_parameter('output_dir', '~/graphen_bags', ParameterDescriptor(
            description='Parent directory of the bags'))
        self.declare_parameter('prefix', 'bag', ParameterDescriptor(
            description='Prefix of the bag directory name'))
        self.declare_parameter('extra_args', '', ParameterDescriptor(
            description='Extra arguments for ros2 bag record'))
        self.declare_parameter('stop_timeout', 10.0, ParameterDescriptor(
            description='Seconds to wait after SIGINT before killing the recorder'))

        self._process = None          # 錄製中的 ros2 bag record
        self._bag_path = None
        self._stopping = []           # 已送出 SIGINT、等待結束的 (process, bag_path, deadline)
        # 子行程意外結束時由 timer 把 recording 改回 false，這次修改不再觸發啟動 / 停止
        self._internal_update = False

        self._ros2 = shutil.which('ros2')
        if self._ros2 is None:
            raise RuntimeError("'ros2' executable not found in PATH")

        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.create_timer(_POLL_PERIOD, self._poll)

        if self.get_parameter('recording').value:
            # 設定檔中就是 true：啟動後立即開始錄製
            error = self._start()
            if error:
                raise RuntimeError(error)
        self.get_logger().info('Bag recorder ready (recording %s).'
                               % ('on' if self._process else 'off'))

    # ── 參數 ──

    def _on_set_parameters(self, params):
        for param in params:
            if param.name == 'stop_timeout' and param.value <= 0.0:
                return SetParametersResult(successful=False,
                                           reason='stop_timeout must be positive')
        for param in params:
            if param.name != 'recording' or self._internal_update:
                continue
            if param.value and self._process is None:
                # 同一次設定中一起修改的 topics 等參數尚未生效，以這次的新值為準
                error = self._start(overrides={p.name: p.value for p in params})
                if error:
                    self.get_logger().error(error)
                    return SetParametersResult(successful=False, reason=error)
            elif not param.value and self._process is not None:
                self._stop()
        return SetParametersResult(successful=True)

    def _value(self, name, overrides):
        return overrides[name] if name in overrides else self.get_parameter(name).value

    # ── 錄製 ──

    def _start(self, overrides=None):
        """啟動 ros2 bag record；失敗時回傳錯誤訊息."""
        overrides = overrides or {}
        topics = [t for t in re.split(r'[\s,;]+', self._value('topics', overrides)) if t]
        if not topics:
            return "Cannot start recording: parameter 'topics' is empty"
        try:
            extra_args = shlex.split(self._value('extra_args', overrides))
        except ValueError as e:
            return f"Cannot start recording: invalid 'extra_args': {e}"

        output_dir = os.path.expanduser(self._value('output_dir', overrides))
        try:
            os.makedirs(output_dir, exist_ok=True)
        except OSError as e:
            return f"Cannot create output directory '{output_dir}': {e}"
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        bag_path = os.path.join(output_dir, f"{self._value('prefix', overrides)}_{stamp}")
        if os.path.exists(bag_path):
            # 同一秒內重新開始：ros2 bag record 不接受已存在的目錄
            return f"Cannot start recording: '{bag_path}' already exists, retry in a second"

        command = [self._ros2, 'bag', 'record', '-o', bag_path, *extra_args, *topics]
        try:
            # 獨立的 process group：終端機的 Ctrl+C 不會直接送到子行程，
            # 結束時由這個節點送 SIGINT 並等待 bag 寫完
            self._process = subprocess.Popen(command, start_new_session=True)
        except OSError as e:
            return f'Cannot start ros2 bag record: {e}'
        self._bag_path = bag_path
        self.get_logger().info(f"Recording {len(topics)} topic(s) to '{bag_path}': "
                               + ' '.join(topics))
        return None

    def _stop(self):
        """送出 SIGINT，不等待（由 _poll 確認結束），讓參數設定立即回應."""
        process, bag_path = self._process, self._bag_path
        self._process = None
        self._bag_path = None
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            deadline = (self.get_clock().now().nanoseconds * 1e-9
                        + self.get_parameter('stop_timeout').value)
            self._stopping.append((process, bag_path, deadline))
            self.get_logger().info(f"Stopping recording '{bag_path}'")
        else:
            self.get_logger().info(f"Recording '{bag_path}' had already ended")

    def _poll(self):
        # 錄製中的子行程意外結束（topic 名稱錯誤之外的錯誤、磁碟滿…）：開關改回 false
        if self._process is not None and self._process.poll() is not None:
            self.get_logger().error(
                f"ros2 bag record exited unexpectedly (code {self._process.returncode}); "
                f"'{self._bag_path}' may be incomplete")
            self._process = None
            self._bag_path = None
            self._internal_update = True
            try:
                self.set_parameters([Parameter('recording', value=False)])
            finally:
                self._internal_update = False

        now = self.get_clock().now().nanoseconds * 1e-9
        still_stopping = []
        for process, bag_path, deadline in self._stopping:
            if process.poll() is not None:
                self.get_logger().info(f"Saved '{bag_path}'")
            elif now > deadline:
                process.kill()
                process.wait()
                self.get_logger().error(
                    f"ros2 bag record did not exit in time and was killed; "
                    f"'{bag_path}' may be incomplete")
            else:
                still_stopping.append((process, bag_path, deadline))
        self._stopping = still_stopping

    def shutdown(self):
        """節點結束前停止錄製並等待 bag 寫完."""
        if self._process is not None:
            self._stop()
        timeout = self.get_parameter('stop_timeout').value
        for process, bag_path, _ in self._stopping:
            try:
                process.wait(timeout=timeout)
                print(f"[bag_recorder] Saved '{bag_path}'", file=sys.stderr)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                print(f"[bag_recorder] Killed ros2 bag record; '{bag_path}' may be incomplete",
                      file=sys.stderr)
        self._stopping = []


def main():
    rclpy.init()
    node = None
    try:
        node = BagRecorder()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        print(f'[bag_recorder] {e}', file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
