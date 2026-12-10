#pragma once
#include <pathplanner/lib/controllers/SwerveDrive.h>
#include <wpi/commands2/SubsystemBase.hpp>

/** Simulated swerve drivetrain. On hardware, supply odometry and measured module velocities. */
class SwerveSubsystem : public wpi::cmd::SubsystemBase {
 public:
  pathplanner::SwerveDrive configureDrive();
  void SimulationPeriodic() override;
 private:
  wpi::math::Pose2d m_pose;
  wpi::math::ChassisVelocities m_speeds;
  std::vector<wpi::math::SwerveModuleVelocity> m_modules =
      std::vector<wpi::math::SwerveModuleVelocity>(4);
};
