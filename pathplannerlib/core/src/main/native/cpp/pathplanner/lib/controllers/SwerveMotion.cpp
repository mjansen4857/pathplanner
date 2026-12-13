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
	if (m_follower)
		m_follower->stop();
	m_follower =
			std::make_unique < PathFollower
					> (std::move(path), m_drive.pose(), m_drive.speeds(), m_condition, m_emit, m_drive.loopPeriod, m_changeTarget, m_drive.followerGains, m_drive.config.maxBrakingAcceleration());
}

void SwerveMotion::pathfind(wpi::math::Pose2d goal, PathConstraints constraints,
		std::shared_ptr<const PathPlannerPath> continuation) {
	m_goal = goal;
	m_constraints = constraints;
	m_continuation = std::move(continuation);
	Pathfinding::ensureInitialized();
	Pathfinding::setStartPosition(m_drive.pose().Translation());
	Pathfinding::setGoalPosition(goal.Translation());
}

void SwerveMotion::tick() {
	if (m_finished)
		return;
	if (m_goal && Pathfinding::isNewPathAvailable()) {
		auto route = Pathfinding::getCurrentPath(*m_constraints,
				m_goal->Rotation());
		if (route)
			follow(std::move(route));
		else if (m_follower) {
			m_follower->stop();
			m_follower.reset();
		}
	}
	if (!m_follower) {
		stop();
		return;
	}
	const auto pose = m_drive.pose();
	const auto speeds = m_drive.speeds();
	const auto desired = m_follower->calculate(pose, speeds);
	m_previous = m_generator.generateSetpoint(m_previous, desired,
			m_goal && !m_constraints->isUnlimited() ?
					m_constraints : std::nullopt, m_drive.loopPeriod);
	m_drive.output(m_previous);
	std::array segment { wpi::math::Pose2d(m_follower->segmentStart(),
			pose.Rotation()), m_follower->targetPose() };
	PPLibTelemetry::update(pose, m_follower->targetPose(), segment, speeds,
			m_previous.robotRelativeSpeeds);
	if (m_follower->isFinished()) {
		m_goal.reset();
		if (m_continuation)
			follow(std::move(m_continuation));
		else
			m_finished = true;
	}
}

void SwerveMotion::stop() {
	auto modules = m_drive.modules();
	for (auto &module : modules)
		module.velocity = 0_mps;
	m_previous = { { }, std::move(modules), DriveFeedforwards::zeros(4) };
	m_drive.output(m_previous);
	PPLibTelemetry::clearPath();
	if (m_follower)
		m_follower->stop();
}
