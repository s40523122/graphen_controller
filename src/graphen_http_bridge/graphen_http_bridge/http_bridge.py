"""
HTTP → BT 的動作請求 bridge（demo 端的「機器人端 HTTP 介面規格」）.

  POST /action   body {"code": <int>}
  GET  /         測試頁（web/action_tester.html，serve_ui 為 true 時），與 API 同來源，不需要 CORS

code 原樣轉成 graphen_interfaces/MotionRequest 的 index 發布給 BT（例如 graphen_bt/trees/demo_actions.xml），
依 BT 回報的 MotionRequestStatus 回應。回應一律是 JSON：
  200 {"ok": true}                                  BT 接受（一般動作收到就回，不等動作做完）
  200 {"ok": true, "result": {...}}                 wait_finished_codes 中的 code（猜拳）：等到 finished，
                                                    帶回 BT 的 result（例如 robot_gesture）
  400 {"ok": false, "error": "invalid request"}     body 不是 {"code": <int>}
  422 {"ok": false, "error": "unknown action"}      BT 不認得這個 code
  409 {"ok": false, "error": "busy"}                BT 拒絕（busy / disabled），或等待結果時被停止（preempted）
  500 {"ok": false, "error": "..."}                 動作失敗、逾時、BT 沒有回應（bt_runner 沒在跑、樹沒有取出請求）
error 會交給 demo 端的 Gemini、可能直接說給訪客聽，所以只用 BT 回報的簡短英文。

auth_token 不是空字串時要帶 `Authorization: Bearer <token>`（demo 規格不驗證，預設空字串）。

參數（設定檔 config/http_bridge.yaml）：
  bind_address        (string)  監聽位址
  port                (int)
  decision_timeout    (double)  等待 BT 判斷（accepted / rejected）的秒數，要小於 demo 端的 ROBOT_TIMEOUT_SEC
  finish_timeout      (double)  wait_finished_codes 從收到請求到回應的上限，要小於 demo 端的 ROBOT_RPS_TIMEOUT_SEC
  wait_finished_codes (int[])   等到動作 finished 才回應的 code
  auth_token          (string)  空字串表示不檢查
  serve_ui            (bool)    是否在 GET / 提供測試頁（頁面會送出讓機器人動作的請求）
  request_topic       (string)
  status_topic        (string)
"""

import hmac
import http.server
import json
import os
import sys
import threading
import time
from urllib.parse import urlsplit

from ament_index_python.packages import get_package_share_directory
from graphen_http_bridge.request_registry import PENDING, RequestRegistry
from graphen_interfaces.msg import MotionRequest, MotionRequestStatus
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

# 請求與狀態都不能漏（client 在等回應），和 BT 節點相同用 reliable
_QOS_DEPTH = 20
# POST body 的上限（只有一個 code，不需要大）
_MAX_BODY_BYTES = 4096
_ACTION_PATH = '/action'
_UI_PATHS = ('/', '/index.html')
_UI_FILE = os.path.join('web', 'action_tester.html')

# BT 已做出判斷（不再是 pending）
_DECIDED_STATES = (
    MotionRequestStatus.ACCEPTED, MotionRequestStatus.REJECTED, MotionRequestStatus.STARTED,
    MotionRequestStatus.FINISHED, MotionRequestStatus.FAILED, MotionRequestStatus.PREEMPTED)
# 動作已結束（等 finished 的 code 用）
_ENDED_STATES = (
    MotionRequestStatus.REJECTED, MotionRequestStatus.FINISHED, MotionRequestStatus.FAILED,
    MotionRequestStatus.PREEMPTED)

_HTTP_OK = 200
_HTTP_BAD_REQUEST = 400
_HTTP_UNAUTHORIZED = 401
_HTTP_NOT_FOUND = 404
_HTTP_CONFLICT = 409
_HTTP_PAYLOAD_TOO_LARGE = 413
_HTTP_UNPROCESSABLE = 422
_HTTP_INTERNAL_ERROR = 500


class HttpBridge(Node):

    def __init__(self):
        super().__init__('http_bridge')
        # 參數值來自設定檔；這裡的預設值只是缺少設定時的保底
        self.declare_parameter('bind_address', '127.0.0.1', ParameterDescriptor(
            description='Address to listen on; 0.0.0.0 to accept other hosts'))
        self.declare_parameter('port', 8080, ParameterDescriptor(description='HTTP port'))
        self.declare_parameter('decision_timeout', 1.5, ParameterDescriptor(
            description='Seconds to wait for the behavior tree to accept or reject'))
        self.declare_parameter('finish_timeout', 9.5, ParameterDescriptor(
            description='Seconds from the request to the reply for wait_finished_codes'))
        self.declare_parameter('wait_finished_codes', [13], ParameterDescriptor(
            description='Codes replied only after the action has finished'))
        self.declare_parameter('auth_token', '', ParameterDescriptor(
            description='Bearer token required by the API; empty disables the check'))
        self.declare_parameter('serve_ui', False, ParameterDescriptor(
            description='Serve the action tester page at GET /'))
        self.declare_parameter('request_topic', '/motion_request', ParameterDescriptor(
            description='graphen_interfaces/MotionRequest topic'))
        self.declare_parameter('status_topic', '/motion_request/status', ParameterDescriptor(
            description='graphen_interfaces/MotionRequestStatus topic'))

        self.bind_address = self.get_parameter('bind_address').value
        self.port = self.get_parameter('port').value
        self.decision_timeout = self.get_parameter('decision_timeout').value
        self.finish_timeout = self.get_parameter('finish_timeout').value
        self.wait_finished_codes = frozenset(self.get_parameter('wait_finished_codes').value)
        self.auth_token = self.get_parameter('auth_token').value
        serve_ui = self.get_parameter('serve_ui').value
        request_topic = self.get_parameter('request_topic').value
        status_topic = self.get_parameter('status_topic').value

        if not 1 <= self.port <= 65535:
            raise RuntimeError(f'port must be between 1 and 65535, got {self.port}')
        if not self.decision_timeout > 0.0:
            raise RuntimeError(
                f'decision_timeout must be greater than zero, got {self.decision_timeout}')
        if not self.finish_timeout >= self.decision_timeout:
            raise RuntimeError(
                f'finish_timeout ({self.finish_timeout}) must not be less than '
                f'decision_timeout ({self.decision_timeout})')

        # 啟動時讀進來：檔案缺少時立即失敗，不要等到有人開頁面才發現
        self.ui_page = None
        if serve_ui:
            ui_path = os.path.join(get_package_share_directory('graphen_http_bridge'), _UI_FILE)
            try:
                with open(ui_path, 'rb') as f:
                    self.ui_page = f.read()
            except OSError as e:
                raise RuntimeError(f'Cannot read the action tester page {ui_path}: {e}') from e

        self.registry = RequestRegistry()

        qos = QoSProfile(depth=_QOS_DEPTH, reliability=ReliabilityPolicy.RELIABLE)
        self._publisher = self.create_publisher(MotionRequest, request_topic, qos)
        self.create_subscription(MotionRequestStatus, status_topic, self._on_status, qos)

        if not self.auth_token:
            self.get_logger().info('No auth_token: requests are not authenticated')

    def handle_action(self, code):
        """送出一個請求並依 BT 的回報決定 HTTP 回應，回傳 (status, payload)."""
        start = time.monotonic()
        request_id = self.registry.create(code)
        try:
            msg = MotionRequest()
            msg.request_id = request_id
            msg.index = code
            self._publisher.publish(msg)
            self.get_logger().info(f'Action request {request_id}: code {code}')
            if self._publisher.get_subscription_count() == 0:
                # bt_runner 沒在跑，或 DDS 還沒探索到（WSL 上偶爾要等一段時間）
                self.get_logger().warn(
                    f'No behavior tree is subscribed to {self._publisher.topic_name}')

            record = self.registry.wait_for(
                request_id, _DECIDED_STATES, start + self.decision_timeout)
            if record['state'] in (MotionRequestStatus.ACCEPTED, MotionRequestStatus.STARTED) \
                    and code in self.wait_finished_codes:
                record = self.registry.wait_for(
                    request_id, _ENDED_STATES, start + self.finish_timeout)
            status, payload = _reply_for(record, code in self.wait_finished_codes)
        finally:
            self.registry.discard(request_id)
        self.get_logger().info(
            f'Action request {request_id}: HTTP {status} {json.dumps(payload)}')
        return status, payload

    def _on_status(self, msg):
        result = dict(zip(msg.result_keys, msg.result_values))
        if not self.registry.update(msg.request_id, msg.state, msg.reason, result):
            return
        self.get_logger().debug(
            f'Action request {msg.request_id} (code {msg.index}): {msg.state}'
            + (f' - {msg.reason}' if msg.reason else ''))


def _reply_for(record, wait_finished):
    """BT 回報的狀態 → (HTTP status, payload)."""
    state = record['state']
    reason = record['reason']
    if state == PENDING:
        return _HTTP_INTERNAL_ERROR, _error('robot not responding')
    if state == MotionRequestStatus.REJECTED:
        if reason == MotionRequestStatus.REASON_UNKNOWN_ACTION:
            return _HTTP_UNPROCESSABLE, _error(reason)
        return _HTTP_CONFLICT, _error(reason or 'rejected')
    if state == MotionRequestStatus.FAILED:
        return _HTTP_INTERNAL_ERROR, _error(reason or 'action failed')
    if state == MotionRequestStatus.PREEMPTED:
        # 等待結果時被停止類的請求中斷
        return _HTTP_CONFLICT, _error(reason or 'stopped')
    if wait_finished and state != MotionRequestStatus.FINISHED:
        return _HTTP_INTERNAL_ERROR, _error('timeout')
    payload = {'ok': True}
    if wait_finished and record['result']:
        payload['result'] = record['result']
    return _HTTP_OK, payload


def _error(message):
    return {'ok': False, 'error': message}


def _make_handler(bridge):

    class Handler(http.server.BaseHTTPRequestHandler):
        # 讓 client 可以 keep-alive
        protocol_version = 'HTTP/1.1'

        def do_GET(self):
            # 頁面本身不需要驗證：它只是一個表單，送出的 POST /action 仍然檢查 auth_token
            if bridge.ui_page is not None and urlsplit(self.path).path in _UI_PATHS:
                self._send(_HTTP_OK, 'text/html; charset=utf-8', bridge.ui_page)
                return
            self._reply(_HTTP_NOT_FOUND, _error('not found'))

        def do_POST(self):
            if self.path != _ACTION_PATH:
                self._reply(_HTTP_NOT_FOUND, _error('not found'))
                return
            if not self._authorized():
                return
            code = self._read_code()
            if code is None:
                return
            self._reply(*bridge.handle_action(code))

        def _read_code(self):
            """讀取並驗證 body 的 code；不合法時回應 400 / 413 並回傳 None."""
            try:
                length = int(self.headers.get('Content-Length', '0'))
            except ValueError:
                length = -1
            if length < 0:
                self._reply(_HTTP_BAD_REQUEST, _error('invalid request'))
                return None
            if length > _MAX_BODY_BYTES:
                self._reply(_HTTP_PAYLOAD_TOO_LARGE, _error('request too large'))
                return None
            try:
                body = json.loads(self.rfile.read(length) or b'{}')
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._reply(_HTTP_BAD_REQUEST, _error('invalid request'))
                return None
            code = body.get('code') if isinstance(body, dict) else None
            # bool 是 int 的子類別，要排除；範圍為 msg 的 int32
            if (not isinstance(code, int) or isinstance(code, bool)
                    or not -2**31 <= code < 2**31):
                self._reply(_HTTP_BAD_REQUEST, _error('invalid request'))
                return None
            return code

        def _authorized(self):
            if not bridge.auth_token:
                return True
            header = self.headers.get('Authorization', '')
            expected = 'Bearer ' + bridge.auth_token
            if hmac.compare_digest(header.encode(), expected.encode()):
                return True
            self._reply(_HTTP_UNAUTHORIZED, _error('unauthorized'))
            return False

        def _reply(self, status, payload):
            self._send(status, 'application/json', json.dumps(payload).encode())

        def _send(self, status, content_type, data):
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, format, *args):
            # 預設寫到 stderr；改用 ROS logger（debug，請求與回應已在 bridge 以 info 記錄）
            bridge.get_logger().debug(f'{self.address_string()} {format % args}')

    return Handler


def main():
    rclpy.init()
    bridge = None
    server = None
    try:
        bridge = HttpBridge()
        server = http.server.ThreadingHTTPServer(
            (bridge.bind_address, bridge.port), _make_handler(bridge))
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        bridge.get_logger().info(
            f'HTTP bridge listening on http://{bridge.bind_address}:{bridge.port}{_ACTION_PATH}')
        if bridge.ui_page is not None:
            bridge.get_logger().info(
                f'Action tester page: http://localhost:{bridge.port}/')
        rclpy.spin(bridge)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, OSError) as e:
        print(f'[http_bridge] {e}', file=sys.stderr)
        return 1
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        if bridge is not None:
            bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
