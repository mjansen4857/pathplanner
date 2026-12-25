#pragma once
#include <span>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>

namespace pathplanner {
/** Publishes live path following data for the GUI. */
class PPLibTelemetry {
public:
	static void enableCompetitionMode();
	static void update(const wpi::math::Pose2d &robot,
			const wpi::math::Pose2d &target,
			std::span<const wpi::math::Pose2d> segment,
			const wpi::math::ChassisVelocities &measured,
			const wpi::math::ChassisVelocities &commanded);
	static void clearPath();
};
}
