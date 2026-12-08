# 外部（graphen_http_bridge 等）請求 BT 播放一組動作：/motion_request。
# index 對應到哪個動作、是否允許，由 BT 的樹決定；結果以 MotionRequestStatus 回報。
#   request_id 由送出端產生、每次請求唯一（狀態以它對應回請求）
#   index      動作編號，意義由樹定義
string request_id
int32 index
