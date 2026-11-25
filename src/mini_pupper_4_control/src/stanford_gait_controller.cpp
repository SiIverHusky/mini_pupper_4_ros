#include "mini_pupper_4_control/stanford_gait_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include "stanford_gait.h"
#include "stanford_kinematics.h"

namespace mini_pupper_4_control
{
namespace
{
constexpr std::array<float, 12> kOffsetsDeg{
  8.0F, 79.0F, 6.0F, -4.0F, -104.0F, -62.0F,
  -1.0F, 36.0F, -5.0F, -6.0F, 1.0F, 25.0F};
constexpr std::array<double, 12> kSigns{
  -1.0, 1.0, -1.0, -1.0, 1.0, 1.0,
  -1.0, 1.0, -1.0, -1.0, 1.0, 1.0};
constexpr std::array<double, 12> kStandDrive{
  0.0, 0.18360514665129954, 0.056627207580955824,
  0.0, -0.18360514665129954, 0.056627207580955824,
  0.0, 0.18360514665129954, 0.056627207580955824,
  0.0, -0.18360514665129954, 0.056627207580955824};
constexpr std::array<double, 12> kStandJoint{
  0.0, 0.18360514665129954, 0.24023235423225536,
  0.0, -0.18360514665129954, -0.24023235423225536,
  0.0, 0.18360514665129954, 0.24023235423225536,
  0.0, -0.18360514665129954, -0.24023235423225536};
constexpr std::array<double, 4> kThighCoefficient{-1.0, 1.0, -1.0, 1.0};
constexpr std::array<double, 4> kCalfCoefficient{1.0, -1.0, 1.0, -1.0};
constexpr float kPi = 3.14159265358979323846F;

float clamp(float value, float low, float high)
{
  return std::max(low, std::min(value, high));
}
}  // namespace

StanfordGaitController::StanfordGaitController()
{
  if (active_instance_.exchange(true)) {
    throw std::logic_error("Only one StanfordGaitController may exist per process");
  }
  reset();
}

StanfordGaitController::~StanfordGaitController()
{
  active_instance_.store(false);
}

void StanfordGaitController::reset()
{
  stanford_gait_reset(height_mm_);
}

StanfordGaitController::JointPositions StanfordGaitController::stand_positions() const
{
  return kStandJoint;
}

const std::array<const char *, StanfordGaitController::kJointCount> &
StanfordGaitController::joint_names()
{
  static const std::array<const char *, kJointCount> names{
    "front_right_hip_joint", "front_right_leg_upper_joint", "front_right_leg_lower_joint",
    "front_left_hip_joint", "front_left_leg_upper_joint", "front_left_leg_lower_joint",
    "back_right_hip_joint", "back_right_leg_upper_joint", "back_right_leg_lower_joint",
    "back_left_hip_joint", "back_left_leg_upper_joint", "back_left_leg_lower_joint"};
  return names;
}

StanfordGaitController::JointPositions StanfordGaitController::step(
  float vx_m_s, float vy_m_s, float wz_rad_s)
{
  if (!std::isfinite(vx_m_s) || !std::isfinite(vy_m_s) || !std::isfinite(wz_rad_s)) {
    reset();
    return stand_positions();
  }

  const float vx_mm_s = clamp(vx_m_s * 1000.0F, -200.0F, 200.0F);
  const float vy_mm_s = clamp(vy_m_s * 1000.0F, -200.0F, 200.0F);
  const float wz = clamp(wz_rad_s, -2.0F, 2.0F);

  sg_foot_t feet[4];
  float servo_deg[13];
  stanford_gait_step(vx_mm_s, vy_mm_s, wz, height_mm_, clearance_mm_, feet);
  stanford_kinematics_servo_deg(feet, servo_deg);

  JointPositions positions{};
  const float ticks_per_degree = 10240.0F / 3100.0F;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const float calibrated_deg = servo_deg[i + 1] + kOffsetsDeg[i];
    const int tick = std::clamp(511 + static_cast<int>(calibrated_deg * ticks_per_degree), 0, 1023);
    const int dd = static_cast<int>(3100.0F - static_cast<float>(tick) * 3100.0F / 1024.0F);
    const float physical_servo_deg =
      (1553.02734375F - static_cast<float>(dd)) / 10.0F - kOffsetsDeg[i];
    const double relative = kSigns[i] * static_cast<double>(physical_servo_deg * kPi / 180.0F);
    const std::size_t leg = i / 3;
    const std::size_t axis = i % 3;
    if (axis < 2) {
      positions[i] = kStandDrive[i] + relative;
    } else {
      const double thigh = positions[i - 1];
      const double knee_drive = kStandDrive[i] + relative;
      positions[i] = (knee_drive - kThighCoefficient[leg] * thigh) / kCalfCoefficient[leg];
    }
  }
  return positions;
}

}  // namespace mini_pupper_4_control
