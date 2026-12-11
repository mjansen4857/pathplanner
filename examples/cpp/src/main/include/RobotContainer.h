#pragma once
#include "subsystems/SwerveSubsystem.h"
#include <pathplanner/lib/auto/AutoBuilder.h>
#include <wpi/tunables/Tunables.hpp>

class RobotContainer {
 public:
  RobotContainer();
  wpi::cmd::CommandPtr GetAutonomousCommand();
  wpi::cmd::CommandPtr GetTeleopPathCommand();
 private:
  wpi::tunables::Tunable<bool> m_takeLeft = wpi::tunables::Add<bool>("Take left teleop route", false);
  SwerveSubsystem m_swerve;
  pathplanner::NamedCommands m_bindings;
  pathplanner::AutoBuilder m_builder{m_swerve.configureDrive(), m_bindings, {&m_swerve}};
};
