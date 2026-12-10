#include "Robot.h"
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/framework/RobotBase.hpp>

void Robot::RobotPeriodic() { wpi::cmd::CommandScheduler::GetInstance().Run(); }

void Robot::AutonomousInit() {
  m_autonomous.emplace(m_container.GetAutonomousCommand());
  wpi::cmd::CommandScheduler::GetInstance().Schedule(*m_autonomous);
}

void Robot::AutonomousExit() {
  if (m_autonomous) m_autonomous->Cancel();
  m_autonomous.reset();
}

#ifndef RUNNING_WPILIB_TESTS
int main() { return wpi::StartRobot<Robot>(); }
#endif
