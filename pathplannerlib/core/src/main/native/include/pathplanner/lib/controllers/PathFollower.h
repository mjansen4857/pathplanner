#pragma once
#include "pathplanner/lib/config/SwerveDriveConfig.h"

#include "pathplanner/lib/path/PathPlannerPath.h"
#include <functional>
#include <limits>
#include <optional>
#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/controller/ProfiledPIDController.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>

namespace pathplanner {
class Pathfinder;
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
			wpi::math::ChassisVelocities speeds, const Pathfinder *planner =
					nullptr);
	const std::shared_ptr<const PathPlannerPath>& path() const {
		return m_path;
	}
	/** Effective limits for the active target, including any pathfinding limits. */
	const PathConstraints& activeConstraints() const {
		return m_constraints;
	}
	/** Preview a distance handoff due this tick without firing any events. */
	const PathNode& targetForReplan(const wpi::math::Translation2d &position,
			const Pathfinder &planner) const;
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
	friend class SwerveMotion;
	void setPathfindingConstraints(PathConstraints constraints);
	void updateConstraints();
	bool eligible(const PathBranch &edge,
			const wpi::math::Translation2d &position,
			const Pathfinder *planner) const;
	void emitMarkers(wpi::math::Translation2d position);
	void enterTarget(wpi::math::Rotation2d heading);
	std::shared_ptr<const PathPlannerPath> m_path;
	std::optional<PathConstraints> m_pathfindingConstraints;
	Condition m_condition;
	EmitEvent m_emit;
	ChangeTargetEvents m_changeTarget;
	const std::vector<std::string> *m_activeEvents = nullptr;
	const PathNode *m_target;
	PathConstraints m_constraints;
	const PathBranch *m_edge = nullptr;
	std::vector<bool> m_fired;
	wpi::math::Translation2d m_start;
	wpi::math::Rotation2d m_heldHeading, m_targetHeading;
	wpi::math::PIDController m_translation, m_crossTrack, m_directRotation;
	wpi::math::ProfiledPIDController<wpi::units::radians> m_rotation;
	wpi::units::meters_per_second_squared_t m_maxBrakingAcceleration;
	wpi::units::radians_per_second_t m_previousOmega;
	bool m_unprofiled = false;
	bool m_finished = false;
};
}
