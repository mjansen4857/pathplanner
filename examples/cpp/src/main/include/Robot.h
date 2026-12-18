#pragma once
#include "RobotContainer.h"
#include <wpi/framework/TimedRobot.hpp>

class Robot : public wpi::TimedRobot {
 public:
  void RobotPeriodic() override;
  void AutonomousInit() override;
  void AutonomousExit() override;
  void TeleopInit() override;
  void TeleopExit() override;
 private:
  RobotContainer m_container;
  std::optional<wpi::cmd::CommandPtr> m_autonomous;
  wpi::cmd::CommandPtr m_teleopPath = m_container.GetTeleopPathCommand();
};
