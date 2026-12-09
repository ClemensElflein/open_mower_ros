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
  plant.observe_pose(2, 3, 0);
  plant.observe_wheels(.2, 0);
  plant.contact(true);
  auto now = Clock::now();
  EXPECT_GT(plant.step(.02, now).vx, 0);
  EXPECT_TRUE(plant.snapshot().charging);
  EXPECT_EQ(plant.step(.02, now + 700ms).vx, 0);
  EXPECT_FALSE(plant.snapshot().live);
  EXPECT_FALSE(plant.snapshot().charging);
}
