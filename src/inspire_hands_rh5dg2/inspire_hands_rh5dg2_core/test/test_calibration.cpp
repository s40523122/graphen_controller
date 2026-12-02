#include <gtest/gtest.h>

#include "inspire_hands_rh5dg2_core/calibration.hpp"

namespace ih = inspire_hands_rh5dg2;

namespace {

// 原 dexterous_hand_hardware 的 pinky_mcp：960 ↔ 1.3089969 rad、1650 ↔ 0 rad
ih::JointCalibration pinky_mcp()
{
  return {960, 1.3089969, 1650, 0.0, 0};
}

}  // namespace

TEST(Calibration, Endpoints)
{
  const auto c = pinky_mcp();
  EXPECT_NEAR(c.to_rad(960), 1.3089969, 1e-9);
  EXPECT_NEAR(c.to_rad(1650), 0.0, 1e-9);
  EXPECT_EQ(c.to_raw(1.3089969), 960);
  EXPECT_EQ(c.to_raw(0.0), 1650);
}

TEST(Calibration, ClampsOutsideRange)
{
  const auto c = pinky_mcp();
  EXPECT_NEAR(c.to_rad(500), 1.3089969, 1e-9);
  EXPECT_NEAR(c.to_rad(2000), 0.0, 1e-9);
  EXPECT_EQ(c.to_raw(-1.0), 1650);
  EXPECT_EQ(c.to_raw(5.0), 960);
}

TEST(Calibration, SymmetricYaw)
{
  // 側擺：150 ↔ 0.26118、-150 ↔ -0.26118
  const ih::JointCalibration c{150, 0.26118, -150, -0.26118, 0};
  EXPECT_NEAR(c.to_rad(0), 0.0, 1e-9);
  EXPECT_EQ(c.to_raw(0.0), 0);
  EXPECT_EQ(c.to_raw(-0.26118), -150);
}

TEST(Calibration, OffsetRoundTrip)
{
  // thumb_mcp：量測值 +40
  const ih::JointCalibration c{1300, 0.6108652, 1560, 0.0, 40};
  // 量測 1400 視為 1440
  EXPECT_NEAR(c.to_rad(1400), c.to_rad(1440 - 40), 1e-12);
  EXPECT_NEAR(c.to_rad(1400), 0.6108652 * (1560 - 1440) / 260.0, 1e-9);
  // 送出目前讀到的位置，送出的原始值等於量測值
  EXPECT_EQ(c.to_raw(c.to_rad(1400)), 1400);
}

TEST(Calibration, Valid)
{
  EXPECT_TRUE(pinky_mcp().valid());
  EXPECT_FALSE((ih::JointCalibration{100, 0.0, 100, 1.0, 0}.valid()));
  EXPECT_FALSE((ih::JointCalibration{100, 1.0, 200, 1.0, 0}.valid()));
}
