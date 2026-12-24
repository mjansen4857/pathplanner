#include "subsystems/SwerveSubsystem.h"
#include <wpi/driverstation/MatchState.hpp>
#include <wpi/driverstation/RobotState.hpp>
#include <wpi/math/geometry/Twist2d.hpp>
#include <wpi/telemetry/Telemetry.hpp>

pathplanner::SwerveDriveConfig SwerveSubsystem::configureDrive() {
  return {.config = pathplanner::RobotConfig::fromGUISettings(),
          .pose = [this] { return m_pose; },
          .resetPose = [this](auto pose) { m_pose = pose; },
          .speeds = [this] { return m_speeds; },
          .modules = [this] { return m_modules; },
          .output = [this](const pathplanner::SwerveSetpoint& setpoint) {
            m_speeds = setpoint.robotRelativeSpeeds;
            m_modules = setpoint.moduleStates;
          },
          .shouldFlip = [] { return wpi::MatchState::GetAlliance() == wpi::Alliance::RED; },
          .loopPeriod = m_loopPeriod};
}

void SwerveSubsystem::ShowPathfindingTarget(const wpi::math::Pose2d& goal) {
  m_field.GetObject("Target")->SetPose(goal);
}

void SwerveSubsystem::Periodic() {
  m_field.SetRobotPose(m_pose);
  m_field.GetObject("Path")->SetPoses(m_activePath.Get());
  if (!wpi::RobotState::IsTeleopEnabled()) {
    m_field.GetObject("Target")->SetPoses({});
  }
  wpi::telemetry::Log("Field", m_field);
}

void SwerveSubsystem::SimulationPeriodic() {
  m_pose = m_pose + wpi::math::Twist2d{m_speeds.vx * m_loopPeriod, m_speeds.vy * m_loopPeriod, m_speeds.omega * m_loopPeriod}.Exp();
}
