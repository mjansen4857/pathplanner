#pragma once
#include "subsystems/SwerveSubsystem.h"
#include <pathplanner/lib/auto/PathPlannerCommands.h>
#include <wpi/tunables/Tunables.hpp>

class RobotContainer {
 public:
  RobotContainer();
  wpi::cmd::CommandPtr GetAutonomousCommand();
  wpi::cmd::CommandPtr GetTeleopPathCommand();
 private:
  wpi::tunables::Tunable<bool> m_takeLeft = wpi::tunables::Add<bool>("Take left teleop route", false);
  wpi::tunables::Tunable<bool> m_runPathfinding =
      wpi::tunables::Add<bool>("Run pathfinding example", false);
  SwerveSubsystem m_swerve;
  pathplanner::AutoBindings m_bindings;
  pathplanner::PathPlannerCommands m_builder{m_swerve.configureDrive(), m_bindings, {&m_swerve}};
};
