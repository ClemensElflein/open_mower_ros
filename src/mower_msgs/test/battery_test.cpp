// SPDX-License-Identifier: GPL-3.0-or-later

#include <gtest/gtest.h>
#include <mower_msgs/battery.h>

#include <limits>

using mower_msgs::BatteryFractionFromVoltage;
using mower_msgs::BatteryFractionOrNaN;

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

// Power.battery_pct documents NaN as "estimate unavailable": a missing sample or an unset threshold
// must not be published as an empty pack, while a real empty reading stays 0.
TEST(BatteryFraction, ReportsInvalidInputsAsUnavailable) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  for (double invalid : {nan, infinity, -infinity}) {
    EXPECT_TRUE(std::isnan(BatteryFractionOrNaN(invalid, 24, 27)));
    EXPECT_TRUE(std::isnan(BatteryFractionOrNaN(27, invalid, 27)));
    EXPECT_TRUE(std::isnan(BatteryFractionOrNaN(27, 24, invalid)));
  }
  EXPECT_TRUE(std::isnan(BatteryFractionOrNaN(27, -1, 27)));
  EXPECT_TRUE(std::isnan(BatteryFractionOrNaN(27, 24, 24)));
  EXPECT_TRUE(std::isnan(BatteryFractionOrNaN(27, 27, 24)));
  EXPECT_TRUE(std::isnan(BatteryFractionOrNaN(27, 0, 0)));  // thresholds not configured yet

  EXPECT_FLOAT_EQ(0.0f, BatteryFractionOrNaN(24, 24, 27));  // a real empty pack
  EXPECT_FLOAT_EQ(0.5f, BatteryFractionOrNaN(25.5, 24, 27));
  EXPECT_FLOAT_EQ(1.0f, BatteryFractionOrNaN(27, 24, 27));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
