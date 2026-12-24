#pragma once
#include "pathplanner/lib/config/SwerveDriveConfig.h"
#include "pathplanner/lib/controllers/PathFollower.h"
#include "pathplanner/lib/util/swerve/SwerveSetpointGenerator.h"

namespace pathplanner {
/** A per-run, scheduler-independent swerve follower. Call tick at the configured loop period. */
class SwerveMotion {
public:
	SwerveMotion(SwerveDriveConfig drive, Condition condition, EmitEvent emit,
			ChangeTargetEvents changeTarget = { });
	void follow(std::shared_ptr<const PathPlannerPath> path);
	void pathfind(wpi::math::Pose2d goal, PathConstraints constraints,
			std::shared_ptr<const PathPlannerPath> continuation = { },
			std::optional<EndTolerance> tolerance = std::nullopt);
	void tick();
	bool isFinished() const {
		return m_finished;
	}
	void stop();
private:
	void startFollower(std::shared_ptr<const PathPlannerPath> path,
			const wpi::math::Pose2d &pose,
			const wpi::math::ChassisVelocities &speeds);
	void holdStill();
	SwerveDriveConfig m_drive;
	Condition m_condition;
	EmitEvent m_emit;
	ChangeTargetEvents m_changeTarget;
	SwerveSetpointGenerator m_generator;
	SwerveSetpoint m_previous;
	std::unique_ptr<PathFollower> m_follower;
	struct PathfindingRequest {
		wpi::math::Pose2d goal;
		PathConstraints constraints;
		std::optional<EndTolerance> tolerance;
	};
	std::optional<PathfindingRequest> m_pathfinding;
	std::shared_ptr<const PathPlannerPath> m_continuation;
	bool m_finished = false;
};
}
