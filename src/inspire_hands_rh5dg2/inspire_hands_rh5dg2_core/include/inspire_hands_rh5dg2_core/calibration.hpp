#ifndef INSPIRE_HANDS_RH5DG2_CORE__CALIBRATION_HPP_
#define INSPIRE_HANDS_RH5DG2_CORE__CALIBRATION_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace inspire_hands_rh5dg2 {

// 單一關節的原始值 ↔ rad 換算：以兩個對應點 (raw_0, rad_0)、(raw_1, rad_1) 定義的線性關係，
// 超出兩點之間的值夾到端點（手的原始值本來就有範圍）。
//
// raw_offset 為量測值的校正：手回報的原始值加上 raw_offset 才是與指令同一個基準的值。
// 讀寫對稱套用：to_rad() 先加、to_raw() 後減，所以「送出目前讀到的位置」不會讓關節移動。
struct JointCalibration {
  double raw_0{0.0};
  double rad_0{0.0};
  double raw_1{1.0};
  double rad_1{1.0};
  int raw_offset{0};

  bool valid() const
  {
    return std::isfinite(raw_0) && std::isfinite(raw_1) && std::isfinite(rad_0) &&
           std::isfinite(rad_1) && raw_0 != raw_1 && rad_0 != rad_1;
  }

  // 手回報的原始值 → rad
  double to_rad(int16_t measured_raw) const
  {
    const double raw = static_cast<double>(measured_raw) + raw_offset;
    const double ratio = std::clamp((raw - raw_0) / (raw_1 - raw_0), 0.0, 1.0);
    return rad_0 + ratio * (rad_1 - rad_0);
  }

  // rad → 要送給手的原始值
  int16_t to_raw(double rad) const
  {
    const double ratio = std::clamp((rad - rad_0) / (rad_1 - rad_0), 0.0, 1.0);
    const double raw = raw_0 + ratio * (raw_1 - raw_0) - raw_offset;
    return static_cast<int16_t>(std::clamp(
        std::lround(raw),
        static_cast<long>(std::numeric_limits<int16_t>::min()),
        static_cast<long>(std::numeric_limits<int16_t>::max())));
  }
};

}  // namespace inspire_hands_rh5dg2

#endif  // INSPIRE_HANDS_RH5DG2_CORE__CALIBRATION_HPP_
