#pragma once
#include <functional>
#include <wpi/math/geometry/Pose2d.hpp>
#include "pathplanner/lib/config/RobotConfig.h"
#include "pathplanner/lib/config/PathFollowerGains.h"
#include "pathplanner/lib/util/swerve/SwerveSetpoint.h"

namespace pathplanner {
/** Robot I/O. Module velocities and setpoints are in FL, FR, BL, BR order. */
struct SwerveDriveConfig {
	static constexpr wpi::units::second_t kDefaultLoopPeriod = 20_ms;
	RobotConfig config;
	std::function<wpi::math::Pose2d()> pose;
	std::function<void(wpi::math::Pose2d)> resetPose;
	std::function<wpi::math::ChassisVelocities()> speeds;
	std::function<std::vector<wpi::math::SwerveModuleVelocity>()> modules;
	std::function<void(const SwerveSetpoint&)> output;
	std::function<bool()> shouldFlip;
	wpi::units::turns_per_second_t maxSteerVelocity = 10_tps;
	wpi::units::second_t loopPeriod = kDefaultLoopPeriod;
	PathFollowerGains followerGains { };
};

}
