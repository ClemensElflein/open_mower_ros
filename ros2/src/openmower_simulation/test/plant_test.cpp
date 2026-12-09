#include "plant.hpp"

#include <gtest/gtest.h>
using openmower::sim::Clock;
using openmower::sim::Plant;
using namespace std::chrono_literals;

TEST(Plant, FeedbackRequiresMotionAndSpindownIsObservable) {
  Plant plant(false, 0, 0, 0);
  plant.heartbeat(0, 0);
  plant.drive(.3, 0);
  plant.blade(true);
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
  EXPECT_EQ(plant.snapshot().vx, 0);
  EXPECT_EQ(plant.snapshot().rpm, 0);
}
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
