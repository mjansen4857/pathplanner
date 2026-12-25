#pragma once
#include <pathplanner/lib/config/SwerveDriveConfig.h>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/nt/StructArrayTopic.hpp>
#include <wpi/smartdashboard/Field2d.hpp>

/** Simulated swerve drivetrain. On hardware, supply odometry and measured module velocities. */
class SwerveSubsystem : public wpi::cmd::SubsystemBase {
 public:
  pathplanner::SwerveDriveConfig configureDrive();
  void ShowPathfindingTarget(const wpi::math::Pose2d& goal);
  void Periodic() override;
  void SimulationPeriodic() override;
 private:
  wpi::Field2d m_field;
  wpi::nt::StructArraySubscriber<wpi::math::Pose2d> m_activePath =
      wpi::nt::NetworkTableInstance::GetDefault()
          .GetStructArrayTopic<wpi::math::Pose2d>("/PathPlanner/activePath")
          .Subscribe({});
  wpi::units::second_t m_loopPeriod = pathplanner::SwerveDriveConfig::kDefaultLoopPeriod;
  wpi::math::Pose2d m_pose;
  wpi::math::ChassisVelocities m_speeds;
  std::vector<wpi::math::SwerveModuleVelocity> m_modules =
      std::vector<wpi::math::SwerveModuleVelocity>(4);
};
