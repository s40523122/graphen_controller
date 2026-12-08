"""
等待回應中的動作請求（不依賴 rclpy）.

HTTP thread 建立請求並等待 BT 回報的狀態，ROS thread 寫入狀態；兩邊以同一個 Condition 交接。
HTTP 回應後就移除（discard），之後才到的狀態（例如一般動作的 started / finished）直接略過。

狀態：pending（已送出，BT 尚未回應），之後為 BT 回報的 MotionRequestStatus.state
（accepted / rejected / started / finished / failed / preempted）。
"""

import threading
import time
import uuid

PENDING = 'pending'


class RequestRegistry:

    def __init__(self):
        self._records = {}
        self._condition = threading.Condition()

    def create(self, index):
        """建立一個 pending 的請求，回傳它的 request_id."""
        request_id = uuid.uuid4().hex
        with self._condition:
            self._records[request_id] = {
                'index': index, 'state': PENDING, 'reason': '', 'result': {}}
        return request_id

    def update(self, request_id, state, reason, result):
        """寫入 BT 回報的狀態；不在等待中的請求（已回應、其他來源發布的）回傳 False."""
        with self._condition:
            record = self._records.get(request_id)
            if record is None:
                return False
            record['state'] = state
            record['reason'] = reason
            if result:
                record['result'] = dict(result)
            self._condition.notify_all()
        return True

    def wait_for(self, request_id, states, deadline):
        """
        等到狀態屬於 states，或到了 deadline（time.monotonic()），回傳當時的記錄（副本）.

        request_id 不存在時回傳 None。
        """
        with self._condition:
            while True:
                record = self._records.get(request_id)
                if record is None or record['state'] in states:
                    return _copy(record)
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return _copy(record)
                self._condition.wait(remaining)

    def discard(self, request_id):
        with self._condition:
            self._records.pop(request_id, None)


def _copy(record):
    if record is None:
        return None
    copied = dict(record)
    copied['result'] = dict(record['result'])
    return copied
