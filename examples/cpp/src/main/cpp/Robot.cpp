#include "Robot.h"
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/framework/RobotBase.hpp>

void Robot::RobotPeriodic() { wpi::cmd::CommandScheduler::GetInstance().Run(); }

void Robot::AutonomousStart() {
  m_autonomous.emplace(m_container.GetAutonomousCommand());
  wpi::cmd::CommandScheduler::GetInstance().Schedule(*m_autonomous);
}

void Robot::AutonomousEnd() {
  if (m_autonomous) m_autonomous->Cancel();
  m_autonomous.reset();
}

void Robot::TeleopStart() {
  wpi::cmd::CommandScheduler::GetInstance().Schedule(m_teleopPath);
}

void Robot::TeleopEnd() { m_teleopPath.Cancel(); }

#ifndef RUNNING_WPILIB_TESTS
int main() { return wpi::StartRobot<Robot>(); }
#endif
