#pragma once
#include "pathplanner/lib/config/SwerveDriveConfig.h"

#include "pathplanner/lib/path/PathPlannerPath.h"
#include <functional>
#include <limits>
#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/controller/ProfiledPIDController.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>

namespace pathplanner {
using Condition = std::function<bool(const std::string&)>;
using EmitEvent = std::function<void(const std::string&)>;
// Previous and next waypoint assignments for one path execution.
using ChangeTargetEvents = std::function<void(const std::vector<std::string>&, const std::vector<std::string>&)>;

/** One execution of a waypoint graph, starting from the measured robot pose. */
class PathFollower {
public:
	PathFollower(std::shared_ptr<const PathPlannerPath> path,
			wpi::math::Pose2d initialPose,
			wpi::math::ChassisVelocities initialSpeeds, Condition condition,
			EmitEvent emit, wpi::units::second_t period =
					SwerveDriveConfig::kDefaultLoopPeriod,
			ChangeTargetEvents changeTarget = { },
			PathFollowerGains gains = { },
			wpi::units::meters_per_second_squared_t maxBrakingAcceleration =
					wpi::units::meters_per_second_squared_t {
							std::numeric_limits<double>::infinity() });
	void stop();
	wpi::math::ChassisVelocities calculate(wpi::math::Pose2d pose,
			wpi::math::ChassisVelocities speeds);
	bool isFinished() const {
		return m_finished;
	}
	const PathNode& target() const {
		return *m_target;
	}
	wpi::math::Pose2d targetPose() const {
		return {m_target->waypoint.position, m_targetHeading};
	}
	const wpi::math::Translation2d& segmentStart() const {
		return m_start;
	}
private:
	void emitMarkers(wpi::math::Translation2d position);
	void enterTarget(wpi::math::Rotation2d heading);
	std::shared_ptr<const PathPlannerPath> m_path;
	Condition m_condition;
	EmitEvent m_emit;
	ChangeTargetEvents m_changeTarget;
	const std::vector<std::string> *m_activeEvents = nullptr;
	const PathNode *m_target;
	const PathBranch *m_edge = nullptr;
	std::vector<bool> m_fired;
	wpi::math::Translation2d m_start;
	wpi::math::Rotation2d m_heldHeading, m_targetHeading;
	wpi::math::PIDController m_translation, m_crossTrack, m_directRotation;
	wpi::math::ProfiledPIDController<wpi::units::radians> m_rotation;
	wpi::units::meters_per_second_squared_t m_maxBrakingAcceleration;
	bool m_unprofiled = false;
	bool m_finished = false;
};
}
