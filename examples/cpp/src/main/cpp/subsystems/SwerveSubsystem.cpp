#include "subsystems/SwerveSubsystem.h"
#include <wpi/driverstation/MatchState.hpp>
#include <wpi/math/geometry/Twist2d.hpp>

pathplanner::SwerveDrive SwerveSubsystem::configureDrive() {
  return {pathplanner::RobotConfig::fromGUISettings(),
          [this] { return m_pose; },
          [this](auto pose) { m_pose = pose; },
          [this] { return m_speeds; },
          [this] { return m_modules; },
          [this](const pathplanner::SwerveSetpoint& setpoint) {
            m_speeds = setpoint.robotRelativeSpeeds;
            m_modules = setpoint.moduleStates;
          },
          [] { return wpi::MatchState::GetAlliance() == wpi::Alliance::RED; }};
}

void SwerveSubsystem::SimulationPeriodic() {
  m_pose = m_pose + wpi::math::Twist2d{m_speeds.vx * 20_ms, m_speeds.vy * 20_ms, m_speeds.omega * 20_ms}.Exp();
}
