#pragma once

#include <wpi/units/mass.hpp>
#include <wpi/units/acceleration.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/force.hpp>
#include <wpi/units/torque.hpp>
#include <wpi/units/moment_of_inertia.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/kinematics/SwerveDriveKinematics.hpp>
#include <wpi/math/linalg/EigenCore.hpp>
#include <vector>
#include "pathplanner/lib/config/ModuleConfig.h"

namespace pathplanner {
class RobotConfig {
public:
	wpi::units::kilogram_t mass;
	wpi::units::kilogram_square_meter_t MOI;
	ModuleConfig moduleConfig;

	std::vector<wpi::math::Translation2d> moduleLocations;

	size_t numModules = 0;
	std::vector<wpi::units::meter_t> modulePivotDistance;
	wpi::units::newton_t wheelFrictionForce;
	wpi::units::newton_meter_t maxTorqueFriction;

	RobotConfig();

	RobotConfig(wpi::units::kilogram_t mass,
			wpi::units::kilogram_square_meter_t MOI, ModuleConfig moduleConfig,
			std::vector<wpi::math::Translation2d> moduleOffsets);

	static RobotConfig fromGUISettings();

	/** Straight-line braking acceleration limited by motor current and wheel grip. */
	wpi::units::meters_per_second_squared_t maxBrakingAcceleration() const;

	/**
	 * Convert robot-relative chassis speeds to a vector of swerve module states.
	 *
	 * @param speeds Robot-relative chassis speeds
	 * @return Vector of swerve module states
	 */
	std::vector<wpi::math::SwerveModuleVelocity> toSwerveModuleVelocities(
			wpi::math::ChassisVelocities speeds) const;

	/**
	 * Convert a vector of swerve module states to robot-relative chassis speeds.
	 * 
	 * @param states Vector of swerve module states
	 * @return Robot-relative chassis speeds
	 */
	wpi::math::ChassisVelocities toChassisVelocities(
			std::vector<wpi::math::SwerveModuleVelocity> states) const;

	/**
	 * Desaturate wheel speeds to respect velocity limits.
	 * 
	 * @param moduleStates The module states to desaturate
	 * @param maxSpeed The maximum speed that the robot can reach while actually driving the robot at full output
	 * @return The desaturated module states
	 */
	std::vector<wpi::math::SwerveModuleVelocity> desaturateWheelSpeeds(
			std::vector<wpi::math::SwerveModuleVelocity> moduleStates,
			wpi::units::meters_per_second_t maxSpeed) const;

	std::vector<wpi::math::Translation2d> chassisForcesToWheelForceVectors(
			wpi::math::ChassisVelocities chassisForces) const;

private:
	wpi::math::SwerveDriveKinematics<4> swerveKinematics;
	wpi::math::Matrixd<4 * 2, 3> swerveForceKinematics;

	static wpi::math::DCMotor getMotorFromSettingsString(std::string motorStr,
			int numMotors);
};
}
