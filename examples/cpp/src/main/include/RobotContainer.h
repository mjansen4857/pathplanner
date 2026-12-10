#pragma once
#include "subsystems/SwerveSubsystem.h"
#include <pathplanner/lib/auto/AutoBuilder.h>

class RobotContainer {
 public:
  RobotContainer();
  wpi::cmd::CommandPtr GetAutonomousCommand();
 private:
  SwerveSubsystem m_swerve;
  pathplanner::NamedCommands m_bindings;
  pathplanner::AutoBuilder m_builder{m_swerve.configureDrive(), m_bindings, {&m_swerve}};
};
