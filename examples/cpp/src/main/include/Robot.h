#pragma once
#include "RobotContainer.h"
#include <wpi/framework/TimedRobot.hpp>

class Robot : public wpi::TimedRobot {
 public:
  void RobotPeriodic() override;
  void AutonomousStart() override;
  void AutonomousEnd() override;
  void TeleopStart() override;
  void TeleopEnd() override;
 private:
  RobotContainer m_container;
  std::optional<wpi::cmd::CommandPtr> m_autonomous;
  wpi::cmd::CommandPtr m_teleopPath = m_container.GetTeleopPathCommand();
};
