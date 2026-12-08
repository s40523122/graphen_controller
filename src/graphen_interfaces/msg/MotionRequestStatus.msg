# BT 對 MotionRequest 的處理狀態：/motion_request/status。同一個請求會依序收到多則。
#   accepted  樹允許這個請求（接著會開始切換）
#   rejected  樹不允許（停用、index 不存在、被同一個 tick 內較新的請求蓋掉…），目前的動作不受影響
#   started   controller 已切換到這個動作
#   finished  動作播完（循環的 BVH、policy、系統模式不會結束，不會收到）
#   failed    切換或播放失敗（不可中斷的動作播放中、內容有誤、逾時…）
#   preempted 較新的請求已切換成功，不再追蹤這個請求（新的請求切換失敗時，舊的繼續追蹤、不會收到）
string ACCEPTED=accepted
string REJECTED=rejected
string STARTED=started
string FINISHED=finished
string FAILED=failed
string PREEMPTED=preempted

# reason：給外部（可能直接說給訪客聽）的簡短英文。下面幾個是約定的值，送出端以它區分拒絕的原因；
# 其他值為一般的說明
string REASON_BUSY=busy
string REASON_UNKNOWN_ACTION=unknown action
string REASON_DISABLED=disabled

string request_id
int32 index
string state
string reason
# 動作的結果（例如猜拳的 robot_gesture），兩個陣列等長、依序成對；沒有結果時為空
string[] result_keys
string[] result_values
