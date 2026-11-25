#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "mini_pupper_4_control/stanford_gait_controller.hpp"

using mini_pupper_4_control::StanfordGaitController;

TEST(StanfordGait, StandMatchesCalibratedDescription)
{
  StanfordGaitController gait;
  const std::array<double, 12> expected{
    0.0, 0.18360514665129954, 0.24023235423225536,
    0.0, -0.18360514665129954, -0.24023235423225536,
    0.0, 0.18360514665129954, 0.24023235423225536,
    0.0, -0.18360514665129954, -0.24023235423225536};
  const auto actual = gait.stand_positions();
  for (std::size_t i = 0; i < actual.size(); ++i) {
    EXPECT_DOUBLE_EQ(actual[i], expected[i]);
  }
}

TEST(StanfordGait, NeutralTickMapsToCalibratedStand)
{
  StanfordGaitController gait;
  const auto expected = gait.stand_positions();
  // The first zero-velocity gait tick is the firmware's neutral stance.
  const auto actual = gait.step(0.0F, 0.0F, 0.0F);
  for (std::size_t i = 0; i < actual.size(); ++i) {
    // Tick/dd quantisation intentionally leaves a sub-degree residual.
    EXPECT_NEAR(actual[i], expected[i], 0.01);
  }
}

TEST(StanfordGait, TrotCycleRepeats)
{
  StanfordGaitController gait;
  for (int i = 0; i < 240; ++i) {
    (void)gait.step(0.1F, 0.0F, 0.0F);
  }
  std::array<StanfordGaitController::JointPositions, 24> first;
  for (auto & positions : first) {
    positions = gait.step(0.1F, 0.0F, 0.0F);
  }
  for (int tick = 0; tick < 24; ++tick) {
    const auto next = gait.step(0.1F, 0.0F, 0.0F);
    for (std::size_t joint = 0; joint < next.size(); ++joint) {
      EXPECT_DOUBLE_EQ(next[joint], first[tick][joint]) << tick << ", " << joint;
    }
  }
}

TEST(StanfordGait, MatchesOfficialFirmwareReference)
{
  StanfordGaitController controller;
  const std::array<StanfordGaitController::JointPositions, 4> expected = {{
    {0.0016976054, 0.2011061630, 0.2402323542, -0.0017930531, -0.1957747276,
     -0.2367416957, -0.0017930531, 0.2011061630, 0.2384870250, -0.0052837116,
     -0.2010107153, -0.2402323542},
    {0.0016976054, 0.2953539426, 0.2280150495, -0.0017930531, -0.2376626296,
     -0.2367416957, -0.0017930531, 0.2377580773, 0.2280150495, -0.0052837116,
     -0.2900225072, -0.2227790617},
    {0.0016976054, 0.3756390882, 0.1983444522, -0.0017930531, -0.0526577289,
     -0.2629216345, -0.0017930531, 0.0579891644, 0.2594309760, -0.0052837116,
     -0.3737983113, -0.1965991229},
    {0.0016976054, 0.3808750760, 0.1931084644, -0.0017930531, -0.1434148500,
     -0.2367416957, -0.0017930531, 0.1487462855, 0.2332510372, -0.0052837116,
     -0.3790342990, -0.1896178059},
  }};

  for (int tick = 0; tick <= 18; ++tick) {
    const auto positions = controller.step(0.08F, 0.0F, 0.0F);
    if (tick % 6 == 0) {
      const auto & reference = expected[tick / 6];
      for (size_t i = 0; i < positions.size(); ++i) {
        EXPECT_NEAR(positions[i], reference[i], 1e-6) << "tick " << tick << " joint " << i;
      }
    }
  }
}

TEST(StanfordGait, CommandsAreClamped)
{
  std::array<StanfordGaitController::JointPositions, 24> a;
  std::array<StanfordGaitController::JointPositions, 24> b;
  {
    StanfordGaitController limited;
    for (auto & positions : a) {
      positions = limited.step(0.2F, -0.2F, 2.0F);
    }
  }
  {
    StanfordGaitController excessive;
    for (auto & positions : b) {
      positions = excessive.step(10.0F, -10.0F, 20.0F);
    }
  }
  EXPECT_EQ(a, b);
}

TEST(StanfordGait, NonFiniteCommandFailsToStand)
{
  StanfordGaitController gait;
  (void)gait.step(0.1F, 0.0F, 0.0F);
  const auto actual = gait.step(std::numeric_limits<float>::quiet_NaN(), 0.0F, 1.0F);
  EXPECT_EQ(actual, gait.stand_positions());
}

TEST(StanfordGait, RejectsConcurrentInstances)
{
  StanfordGaitController first;
  EXPECT_THROW({StanfordGaitController second;}, std::logic_error);
}
