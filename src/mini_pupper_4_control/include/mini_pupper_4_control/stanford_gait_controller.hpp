#ifndef MINI_PUPPER_4_CONTROL__STANFORD_GAIT_CONTROLLER_HPP_
#define MINI_PUPPER_4_CONTROL__STANFORD_GAIT_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <cstddef>

namespace mini_pupper_4_control
{

// The unchanged firmware gait uses file-static state; enforce one live instance.
class StanfordGaitController
{
public:
  static constexpr std::size_t kJointCount = 12;
  using JointPositions = std::array<double, kJointCount>;

  StanfordGaitController();
  ~StanfordGaitController();
  StanfordGaitController(const StanfordGaitController &) = delete;
  StanfordGaitController & operator=(const StanfordGaitController &) = delete;
  StanfordGaitController(StanfordGaitController &&) = delete;
  StanfordGaitController & operator=(StanfordGaitController &&) = delete;

  void reset();
  JointPositions stand_positions() const;
  JointPositions step(float vx_m_s, float vy_m_s, float wz_rad_s);

  static const std::array<const char *, kJointCount> & joint_names();

  float height_mm_{70.0F};
  float clearance_mm_{20.0F};

private:
  inline static std::atomic<bool> active_instance_{false};
};

}  // namespace mini_pupper_4_control

#endif  // MINI_PUPPER_4_CONTROL__STANFORD_GAIT_CONTROLLER_HPP_
