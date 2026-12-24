#include "pathplanner/lib/controllers/SwerveMotion.h"
#include "pathplanner/lib/pathfinding/Pathfinding.h"
#include "pathplanner/lib/util/PPLibTelemetry.h"

using namespace pathplanner;

SwerveMotion::SwerveMotion(SwerveDriveConfig drive, Condition condition,
		EmitEvent emit, ChangeTargetEvents changeTarget) : m_drive(
		std::move(drive)), m_condition(std::move(condition)), m_emit(
		std::move(emit)), m_changeTarget(std::move(changeTarget)), m_generator(
		m_drive.config, m_drive.maxSteerVelocity), m_previous {
		m_drive.speeds(), m_drive.modules(), DriveFeedforwards::zeros(4) } {
	if (m_previous.moduleStates.size() != 4)
		throw std::invalid_argument("Expected four swerve module velocities");
}

void SwerveMotion::follow(std::shared_ptr<const PathPlannerPath> path) {
	m_pathfinding.reset();
	m_continuation.reset();
	startFollower(std::move(path), m_drive.pose(), m_drive.speeds());
}

void SwerveMotion::startFollower(std::shared_ptr<const PathPlannerPath> path,
		const wpi::math::Pose2d &pose,
		const wpi::math::ChassisVelocities &speeds) {
	if (m_follower)
		m_follower->stop();
	m_follower =
			std::make_unique < PathFollower
					> (std::move(path), pose, speeds, m_condition, m_emit, m_drive.loopPeriod, m_changeTarget, m_drive.followerGains, m_drive.config.maxBrakingAcceleration());
}

void SwerveMotion::pathfind(wpi::math::Pose2d goal, PathConstraints constraints,
		std::shared_ptr<const PathPlannerPath> continuation,
		std::optional<EndTolerance> tolerance) {
	m_pathfinding = PathfindingRequest { goal, constraints, tolerance };
	m_continuation = std::move(continuation);
	Pathfinding::setStartPosition(m_drive.pose().Translation());
	Pathfinding::setGoalPosition(goal.Translation());
}

void SwerveMotion::tick() {
	if (m_finished)
		return;
	const auto pose = m_drive.pose();
	const auto speeds = m_drive.speeds();
	auto *planner = m_pathfinding ? &Pathfinding::getPathfinder() : nullptr;
	if (planner && planner->isNewPathAvailable()) {
		const auto &position = pose.Translation();
		auto active = m_follower ? m_follower->path() : nullptr;
		const auto *target =
				m_follower ?
						&m_follower->targetForReplan(position, *planner) :
						nullptr;
		auto route = planner->getPathUpdate(position, active, target,
				m_pathfinding->constraints, m_pathfinding->goal.Rotation(),
				m_pathfinding->tolerance);
		if (!route) {
			stop();
			return;
		}
		if (route != active) {
			startFollower(std::move(route), pose, speeds);
			m_follower->setPathfindingConstraints(m_pathfinding->constraints);
		}
	}
	if (!m_follower) {
		holdStill();
		return;
	}
	const auto desired = m_follower->calculate(pose, speeds, planner);
	m_previous = m_generator.generateSetpoint(m_previous, desired,
			m_drive.loopPeriod);
	m_drive.output(m_previous);
	std::array segment { wpi::math::Pose2d(m_follower->segmentStart(),
			pose.Rotation()), m_follower->targetPose() };
	PPLibTelemetry::update(pose, m_follower->targetPose(), segment, speeds,
			m_previous.robotRelativeSpeeds);
	if (m_follower->isFinished()) {
		m_pathfinding.reset();
		if (m_continuation)
			startFollower(std::move(m_continuation), pose, speeds);
		else
			m_finished = true;
	}
}

void SwerveMotion::stop() {
	m_finished = true;
	if (m_follower)
		m_follower->stop();
	holdStill();
}

void SwerveMotion::holdStill() {
	auto modules = m_drive.modules();
	for (auto &module : modules)
		module.velocity = 0_mps;
	m_previous = { { }, std::move(modules), DriveFeedforwards::zeros(4) };
	m_drive.output(m_previous);
	PPLibTelemetry::clearPath();
}
