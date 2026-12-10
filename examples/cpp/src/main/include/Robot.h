#pragma once
#include "RobotContainer.h"
#include <wpi/framework/TimedRobot.hpp>

class Robot : public wpi::TimedRobot {
 public:
  void RobotPeriodic() override;
  void AutonomousInit() override;
  void AutonomousExit() override;
 private:
  RobotContainer m_container;
  std::optional<wpi::cmd::CommandPtr> m_autonomous;
};
