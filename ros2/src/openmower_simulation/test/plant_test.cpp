#include "plant.hpp"

#include <gtest/gtest.h>
using openmower::sim::Clock;
using openmower::sim::Plant;
using namespace std::chrono_literals;

/// Verify that the initial chassis pose leaves the configured contact location unchanged.
TEST(Plant, FastPlantInitialPosePreservesDockContact) {
  Plant plant(false, {-2.0, 3.0, 0.5}, {4.0, 5.0, -0.75});
  const auto now = Clock::now();
  plant.step(.02, now);
  const auto initial = plant.snapshot();
  EXPECT_DOUBLE_EQ(initial.x, 4.0);
  EXPECT_DOUBLE_EQ(initial.y, 5.0);
  EXPECT_DOUBLE_EQ(initial.yaw, -0.75);
  EXPECT_FALSE(initial.contact);
  EXPECT_FALSE(initial.charging);

  plant.place(plant.dock());
  plant.step(.02, now + 20ms);
  const auto docked = plant.snapshot();
  EXPECT_DOUBLE_EQ(docked.x, -2.0);
  EXPECT_DOUBLE_EQ(docked.y, 3.0);
  EXPECT_DOUBLE_EQ(docked.yaw, 0.5);
  EXPECT_TRUE(docked.contact);
  EXPECT_TRUE(docked.charging);
}

/// Check that blade feedback follows physical acceleration and measurable coast-down.
TEST(Plant, FeedbackRequiresMotionAndSpindownIsObservable) {
  Plant plant(false, 0, 0, 0);
  plant.heartbeat(0, 0);
  plant.drive(.3, 0);
  plant.blade(0.65);
  auto t = Clock::now();
  for (int i = 0; i < 20; i++) plant.step(.02, t + i * 20ms);
  ASSERT_GT(plant.snapshot().x, .05);
  ASSERT_GT(plant.snapshot().rpm, 500);
  plant.stop(true);
  plant.step(.02, t + 420ms);
  EXPECT_EQ(plant.snapshot().reasons & 5, 5);
  EXPECT_GT(plant.snapshot().rpm, 0);
  plant.stop(false);
  plant.step(.02, t + 440ms);
  EXPECT_EQ(plant.snapshot().reasons & 5, 1);
  plant.heartbeat(0, 1);
  for (int i = 23; i < 75; i++) plant.step(.02, t + i * 20ms);
  EXPECT_EQ(plant.snapshot().wheel_vx, 0);
  EXPECT_EQ(plant.snapshot().rpm, 0);
}
/// Check independent expiry of Gazebo motion and charging contact observations.
TEST(Plant, ExternalSensorsAndContactExpireIndependently) {
  Plant plant(true, 2, 3, 0);
  plant.heartbeat(0, 0);
  plant.drive(.4, 0);
  auto now = Clock::now();
  plant.observe_clock(20'000'000, now);
  plant.observe_pose(2, 3, 0, 20'000'000, now);
  plant.observe_wheels(.2, 0, 20'000'000, now);
  plant.contact(true, 20'000'000, now);
  EXPECT_GT(plant.step(.02, now).vx, 0);
  EXPECT_TRUE(plant.snapshot().charging);
  EXPECT_EQ(plant.step(.02, now + 700ms).vx, 0);
  EXPECT_FALSE(plant.snapshot().live);
  EXPECT_FALSE(plant.snapshot().charging);
}

/// Require measured coast-down through rest before the rotor can reverse.
TEST(Plant, ReversalMeasuresCoastingDirectionAndRestBeforeNegativeRPM) {
  Plant plant(false, 0, 0, 0);
  plant.heartbeat(0, 0);
  plant.blade(.65);
  const auto now = Clock::now();
  for (int i = 0; i < 10; ++i) plant.step(.02, now + i * 20ms);
  ASSERT_GT(plant.snapshot().rpm, 500.);
  plant.blade(-.65);
  plant.step(.02, now + 200ms);
  EXPECT_GT(plant.snapshot().rpm, 0.);
  bool measured_rest = false;
  for (int i = 11; i < 30; ++i) {
    plant.step(.02, now + i * 20ms);
    if (plant.snapshot().rpm == 0.) measured_rest = true;
    if (plant.snapshot().rpm < 0.) EXPECT_TRUE(measured_rest);
  }
  EXPECT_LT(plant.snapshot().rpm, -500.);
}

/// Verify that wheel slip produces no chassis motion for the simulated GPS receiver.
TEST(Plant, SpinningWheelsCannotSupplyChassisOrGNSSMotion) {
  Plant plant(false, 0, 0, 0);
  plant.heartbeat(0, 0);
  plant.wheels_stuck(true);
  plant.drive(.3, .1);
  plant.step(.02, Clock::now());
  const auto sample = plant.snapshot();
  EXPECT_GT(sample.wheel_vx, 0.);
  EXPECT_DOUBLE_EQ(sample.x, 0.);
  EXPECT_DOUBLE_EQ(sample.motion.forward, 0.);
  EXPECT_DOUBLE_EQ(sample.motion.yaw_rate, 0.);
}

/// Require a clock, pose and wheel feedback before external physics becomes live.
TEST(Plant, ExternalStartupRequiresRealClockPoseAndWheelObservations) {
  Plant plant(true, 2, 3, 0);
  plant.heartbeat(0, 0);
  const auto now = Clock::now();
  plant.step(.02, now);
  EXPECT_FALSE(plant.snapshot().live);
  EXPECT_EQ(plant.snapshot().physics_stamp, 0);
  plant.observe_pose(2.1, 3, 0, 20'000'000, now);
  plant.observe_wheels(.2, 0, 20'000'000, now);
  plant.contact(true, 20'000'000, now);
  plant.observe_clock(0, now + 10ms);
  plant.step(.02, now + 20ms);
  EXPECT_FALSE(plant.snapshot().live);
  EXPECT_FALSE(plant.snapshot().contact);

  plant.observe_clock(20'000'000, now + 30ms);
  plant.step(.02, now + 30ms);
  EXPECT_TRUE(plant.snapshot().live);
  EXPECT_EQ(plant.snapshot().physics_stamp, 20'000'000);
  EXPECT_TRUE(plant.snapshot().contact);
  EXPECT_DOUBLE_EQ(plant.snapshot().x, 2.1);

  plant.observe_clock(20'000'000, now + 600ms);
  plant.observe_pose(50, 50, 0, 20'000'000, now + 600ms);
  plant.observe_wheels(1, 1, 20'000'000, now + 600ms);
  plant.contact(true, 20'000'000, now + 600ms);
  plant.step(.02, now + 600ms);
  EXPECT_FALSE(plant.snapshot().live);
  EXPECT_FALSE(plant.snapshot().contact);
  EXPECT_DOUBLE_EQ(plant.snapshot().x, 2.1);
}

/// Check that clock reset invalidates samples until a new physics sequence arrives.
TEST(Plant, ResetClockNeedsFreshPhysicsBeforeRestoringFeedback) {
  Plant plant(true, 0, 0, 0);
  const auto now = Clock::now();
  plant.heartbeat(0, 0);
  plant.observe_clock(3'000'000'000, now);
  plant.observe_pose(0, 0, 0, 3'000'000'000, now);
  plant.observe_wheels(0, 0, 3'000'000'000, now);
  plant.step(.02, now);
  EXPECT_TRUE(plant.snapshot().live);

  plant.observe_clock(20'000'000, now + 20ms);
  plant.observe_pose(5, 0, 0, 3'000'000'000, now + 20ms);
  plant.observe_pose(0, 0, 0, 20'000'000, now + 20ms);
  plant.step(.02, now + 20ms);
  EXPECT_FALSE(plant.snapshot().live);
  plant.observe_wheels(0, 0, 20'000'000, now + 30ms);
  plant.step(.02, now + 30ms);
  EXPECT_TRUE(plant.snapshot().live);
  EXPECT_EQ(plant.snapshot().physics_stamp, 20'000'000);
  EXPECT_DOUBLE_EQ(plant.snapshot().x, 0);
}

/// Check that a rewind to zero drops buffered physics and immediately stops motion.
TEST(Plant, RewindToZeroStopsImmediatelyAndDropsBufferedPhysics) {
  Plant plant(true, 0, 0, 0);
  plant.heartbeat(0, 0);
  plant.drive(.3, 0);
  plant.blade(0.65);
  const auto now = Clock::now();
  constexpr int64_t old_stamp = 2'000'000'000;
  constexpr int64_t new_stamp = 20'000'000;
  plant.observe_clock(old_stamp, now);
  plant.observe_pose(5, 0, 0, old_stamp, now);
  plant.observe_wheels(.3, 0, old_stamp, now);
  plant.contact(true, old_stamp, now);
  ASSERT_DOUBLE_EQ(plant.step(.02, now).vx, .3);
  ASSERT_TRUE(plant.snapshot().charging);
  const auto previous_rpm = plant.snapshot().rpm;

  plant.observe_clock(0, now + 20ms);
  EXPECT_FALSE(plant.snapshot().live);
  EXPECT_FALSE(plant.snapshot().contact);
  EXPECT_FALSE(plant.snapshot().charging);
  EXPECT_EQ(plant.snapshot().physics_stamp, 0);
  EXPECT_DOUBLE_EQ(plant.step(.02, now + 20ms).vx, 0);
  EXPECT_LT(plant.snapshot().rpm, previous_rpm);

  plant.observe_pose(6, 0, 0, old_stamp + new_stamp, now + 21ms);
  plant.observe_wheels(.4, 0, old_stamp + new_stamp, now + 21ms);
  plant.contact(true, old_stamp + new_stamp, now + 21ms);
  plant.observe_clock(0, now + 22ms);
  EXPECT_EQ(plant.snapshot().physics_stamp, 0);
  plant.observe_clock(new_stamp, now + 40ms);
  EXPECT_DOUBLE_EQ(plant.step(.02, now + 40ms).vx, 0);
  EXPECT_FALSE(plant.snapshot().live);

  plant.observe_pose(0, 0, 0, new_stamp, now + 41ms);
  plant.contact(true, new_stamp, now + 41ms);
  plant.step(.02, now + 41ms);
  EXPECT_FALSE(plant.snapshot().live);
  EXPECT_FALSE(plant.snapshot().charging);

  plant.observe_wheels(.1, 0, new_stamp, now + 42ms);
  EXPECT_DOUBLE_EQ(plant.step(.02, now + 42ms).vx, 0);
  EXPECT_TRUE(plant.snapshot().live);
  EXPECT_TRUE(plant.snapshot().charging);
  EXPECT_EQ(plant.snapshot().physics_stamp, new_stamp);
  EXPECT_DOUBLE_EQ(plant.snapshot().x, 0);
  EXPECT_DOUBLE_EQ(plant.snapshot().wheel_vx, .1);
}
