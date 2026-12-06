#ifndef GRAPHEN_BT_NODES__AXIS_SERVO_VELOCITY_HPP_
#define GRAPHEN_BT_NODES__AXIS_SERVO_VELOCITY_HPP_

#include <chrono>
#include <optional>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"

namespace graphen::bt {

// 單軸的視覺伺服速度選擇：影像中的正規化誤差 → 這一軸的關節速度命令（deg/s，分段）。
//
// 相機裝在頭上：誤差 × 半個視野（粗估即可，不需要校正）≈ 還要轉的角度。影像與命令都有延遲，
// 這段期間頭還會以目前的速度繼續轉，所以先扣掉「目前速度 × latency」得到預測的剩餘角度：
//   remaining = sign × error × fov/2 − velocity × latency
//   |remaining| < stop × fov/2     → 0（預測在延遲期間就會到達：現在就停，不會衝過頭）
//   否則                           → gain × remaining，大小以 v_step 為級距（無條件捨去），
//                                    限制在 [v_min, v_max]
// 速度隨剩餘角度遞減，越接近越慢；以級距取整，只有跨過級距時命令才改變（低頻）。
// 移動中預測會越過目標（剩餘角度與目前方向相反）時先停，不直接反向。
// 同方向移動中只減速；|error| 比上一個 tick 大（目標在遠離）時才允許加速。
//
// 停下後的遲滯：
//   - 停下後 latency 秒內維持 0：這段期間的影像還是停下前拍的，會誤以為還沒到
//     （velocity 被樹的其他分支歸零時也算停下）
//   - 之後 |error| > start 才重新啟動（start > stop，避免在中央附近反覆啟停）
//
// Ports：
//   error      (double) 正規化誤差（GetPixelError 的 err_x / err_y，-1..1）
//   sign       (double) 誤差 → 關節方向的正負號（±1，依相機與關節的軸向）
//   fov        (double) 這個方向的視野（deg），粗估即可；只影響增益與門檻的換算
//   gain       (double) 比例增益（1/s）：速度 = gain × 剩餘角度。gain × latency 要明顯小於 1
//   v_max      (double) 最大速度（deg/s），不能超過 controller 的編舞上限
//   v_min      (double) 最小速度（deg/s），剩餘角度很小時也至少用這個速度
//   v_step     (double) 速度級距（deg/s），> 0
//   latency    (double) 從拍照到命令生效的總延遲估計（s）
//   stop       (double) 停止範圍（正規化誤差）
//   start      (double) 停下後重新啟動的門檻（正規化誤差），應大於 stop
//   velocity   (double, inout) 這一軸目前的速度命令（deg/s）；讀取上一次的值、寫入新的值
class AxisServoVelocity : public BT::SyncActionNode {
public:
  AxisServoVelocity(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  // 最近一次從移動變成停止的時間（遲滯用）
  std::optional<std::chrono::steady_clock::time_point> stopped_at_;
  // 上一次輸出的速度：輸入的 velocity 被樹歸零時，用來判斷「剛停下」
  double last_output_{0.0};
  // 上一個 tick 的 |error|：同方向移動中，只有誤差變大（目標遠離）時才允許加速
  std::optional<double> last_abs_error_;
};

}  // namespace graphen::bt

#endif  // GRAPHEN_BT_NODES__AXIS_SERVO_VELOCITY_HPP_
