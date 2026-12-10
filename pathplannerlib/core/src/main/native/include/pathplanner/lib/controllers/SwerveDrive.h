#pragma once
#include "pathplanner/lib/controllers/PathFollower.h"
#include "pathplanner/lib/util/swerve/SwerveSetpointGenerator.h"

namespace pathplanner {
/** Robot I/O. Module velocities and setpoints are in FL, FR, BL, BR order. */
struct SwerveDrive {
	RobotConfig config;
	std::function<wpi::math::Pose2d()> pose;
	std::function<void(wpi::math::Pose2d)> resetPose;
	std::function<wpi::math::ChassisVelocities()> speeds;
	std::function<std::vector<wpi::math::SwerveModuleVelocity>()> modules;
	std::function<void(const SwerveSetpoint&)> output;
	std::function<bool()> shouldFlip;
	wpi::units::turns_per_second_t maxSteerVelocity = 10_tps;
};

/** A per-run, scheduler-independent swerve follower. Call tick once every 20 ms. */
class SwerveMotion {
public:
	SwerveMotion(SwerveDrive drive, Condition condition, EmitEvent emit);
	void follow(std::shared_ptr<const PathPlannerPath> path);
	void pathfind(wpi::math::Pose2d goal, PathConstraints constraints,
			std::shared_ptr<const PathPlannerPath> continuation = { });
	void tick();
	bool isFinished() const {
		return m_finished;
	}
	void stop();
private:
	SwerveDrive m_drive;
	Condition m_condition;
	EmitEvent m_emit;
	SwerveSetpointGenerator m_generator;
	SwerveSetpoint m_previous;
	std::unique_ptr<PathFollower> m_follower;
	std::optional<wpi::math::Pose2d> m_goal;
	std::optional<PathConstraints> m_constraints;
	std::shared_ptr<const PathPlannerPath> m_continuation;
	bool m_finished = false;
};
}
