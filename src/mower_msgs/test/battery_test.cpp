// SPDX-License-Identifier: GPL-3.0-or-later

#include <gtest/gtest.h>
#include <mower_msgs/battery.h>

#include <limits>

using mower_msgs::BatteryFractionFromVoltage;

TEST(BatteryFraction, ClampsVoltageOutsideConfiguredRange) {
  EXPECT_DOUBLE_EQ(0.0, BatteryFractionFromVoltage(23, 24, 27));
  EXPECT_DOUBLE_EQ(0.0, BatteryFractionFromVoltage(24, 24, 27));
  EXPECT_DOUBLE_EQ(0.5, BatteryFractionFromVoltage(25.5, 24, 27));
  EXPECT_DOUBLE_EQ(1.0, BatteryFractionFromVoltage(27, 24, 27));
  EXPECT_DOUBLE_EQ(1.0, BatteryFractionFromVoltage(29, 24, 27));
}

TEST(BatteryFraction, RejectsInvalidVoltageAndThresholds) {
  const double infinity = std::numeric_limits<double>::infinity();
  for (double invalid : {std::numeric_limits<double>::quiet_NaN(), infinity, -infinity}) {
    EXPECT_DOUBLE_EQ(0.0, BatteryFractionFromVoltage(invalid, 24, 27));
    EXPECT_DOUBLE_EQ(0.0, BatteryFractionFromVoltage(27, invalid, 27));
    EXPECT_DOUBLE_EQ(0.0, BatteryFractionFromVoltage(27, 24, invalid));
  }
  EXPECT_DOUBLE_EQ(0.0, BatteryFractionFromVoltage(27, -1, 27));
  EXPECT_DOUBLE_EQ(0.0, BatteryFractionFromVoltage(27, 24, 24));
  EXPECT_DOUBLE_EQ(0.0, BatteryFractionFromVoltage(27, 27, 24));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
