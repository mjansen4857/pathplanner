#include "subsystems/SwerveSubsystem.h"
#include <wpi/driverstation/MatchState.hpp>
#include <wpi/fields/fields.hpp>
#include <wpi/math/geometry/Twist2d.hpp>
#include <wpi/telemetry/Telemetry.hpp>

namespace {
// PathPlanner uses field-center coordinates. Field2d draws from the lower-left corner.
wpi::math::Pose2d fieldPose(const wpi::math::Pose2d& pose) {
  static const auto field = wpi::fields::GetField(wpi::fields::FieldId::FRC_2024_CRESCENDO);
  static const wpi::math::Translation2d center{field.GetLength() / 2, field.GetWidth() / 2};
  return {pose.Translation() + center, pose.Rotation()};
}
}  // namespace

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

void SwerveSubsystem::Periodic() {
  m_field.SetRobotPose(fieldPose(m_pose));
  auto path = m_activePath.Get();
  for (auto& pose : path) {
    pose = fieldPose(pose);
  }
  m_field.GetObject("Path")->SetPoses(path);
  wpi::telemetry::Log("Field", m_field);
}

void SwerveSubsystem::SimulationPeriodic() {
  m_pose = m_pose + wpi::math::Twist2d{m_speeds.vx * m_loopPeriod, m_speeds.vy * m_loopPeriod, m_speeds.omega * m_loopPeriod}.Exp();
}
