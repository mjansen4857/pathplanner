#include "pathplanner/lib/controllers/PathFollower.h"
#include "pathplanner/lib/pathfinding/Pathfinder.h"
#include <algorithm>
#include <numbers>
#include <utility>

using namespace pathplanner;

namespace {
wpi::math::ProfiledPIDController<wpi::units::radians>::Constraints rotationLimits(
		const PathConstraints &constraints) {
	auto velocity = constraints.getMaxAngularVelocity();
	auto acceleration = constraints.getMaxAngularAcceleration();
	// WPILib requires positive limits even when calculate() bypasses the profile.
	if (velocity == 0_rad_per_s || acceleration == 0_rad_per_s_sq)
		return {1_rad_per_s, 1_rad_per_s_sq};
	return {velocity, acceleration};
}

double progress(wpi::math::Translation2d start, wpi::math::Translation2d end,
		wpi::math::Translation2d position) {
	auto dx = (end.X() - start.X()).value(), dy = (end.Y() - start.Y()).value();
	double lengthSquared = dx * dx + dy * dy;
	if (lengthSquared == 0)
		return 0.0;
	return std::clamp(
			((position.X() - start.X()).value() * dx
					+ (position.Y() - start.Y()).value() * dy) / lengthSquared,
			0.0, 1.0);
}
}

PathFollower::PathFollower(std::shared_ptr<const PathPlannerPath> path,
		wpi::math::Pose2d pose, wpi::math::ChassisVelocities speeds,
		Condition condition, EmitEvent emit, wpi::units::second_t period,
		ChangeTargetEvents changeTarget, PathFollowerGains gains,
		wpi::units::meters_per_second_squared_t maxBrakingAcceleration) : m_path(
		std::move(path)), m_condition(std::move(condition)), m_emit(
		std::move(emit)), m_changeTarget(std::move(changeTarget)), m_target(
		&m_path->root()), m_constraints(m_target->waypoint.constraints), m_start(
		pose.Translation()), m_translation(gains.translation.kP,
		gains.translation.kI, gains.translation.kD, period), m_crossTrack(
		gains.crossTrack.kP, gains.crossTrack.kI, gains.crossTrack.kD, period), m_directRotation(
		gains.rotation.kP, gains.rotation.kI, gains.rotation.kD, period), m_rotation(
		gains.rotation.kP, gains.rotation.kI, gains.rotation.kD,
		rotationLimits(m_constraints), period), m_maxBrakingAcceleration(
		maxBrakingAcceleration), m_previousOmega(speeds.omega) {
	if (!(maxBrakingAcceleration > 0_mps_sq))
		throw std::invalid_argument("Braking acceleration must be positive");
	if (!(period > 0_s) || !std::isfinite(period.value()))
		throw std::invalid_argument("Loop period must be finite and positive");
	if (!gains.translation.isValid() || !gains.crossTrack.isValid()
			|| !gains.rotation.isValid())
		throw std::invalid_argument("PID gains must be finite and nonnegative");
	m_directRotation.EnableContinuousInput(-std::numbers::pi, std::numbers::pi);
	m_rotation.EnableContinuousInput(-180_deg, 180_deg);
	m_rotation.Reset(pose.Rotation().Radians(), speeds.omega);
	enterTarget(pose.Rotation());
}

void PathFollower::setPathfindingConstraints(PathConstraints constraints) {
	m_pathfindingConstraints = constraints;
	updateConstraints();
}

void PathFollower::updateConstraints() {
	m_constraints = m_target->waypoint.constraints;
	if (m_pathfindingConstraints)
		m_constraints = m_constraints.min(*m_pathfindingConstraints);
	m_rotation.SetConstraints(rotationLimits(m_constraints));
}

void PathFollower::enterTarget(wpi::math::Rotation2d heading) {
	updateConstraints();
	m_heldHeading = heading;
	m_targetHeading = heading;
	const auto &next = m_target->waypoint.events;
	if (m_changeTarget) {
		const auto *previous = m_activeEvents;
		m_activeEvents = next.empty() ? nullptr : &next;
		if (previous)
			m_changeTarget(*previous, next);
		else if (!next.empty())
			m_changeTarget( { }, next);
	} else {
		for (const auto &name : next)
			m_emit(name);
	}
}

void PathFollower::stop() {
	m_finished = true;
	if (auto *previous = std::exchange(m_activeEvents, nullptr)) {
		m_changeTarget(*previous, { });
	}
}

void PathFollower::emitMarkers(wpi::math::Translation2d position) {
	if (!m_edge)
		return;
	auto end = m_target->waypoint.position;
	auto length = m_start.Distance(end);
	if (length == 0_m)
		return;
	double ratio = position.Distance(end) / length;
	for (size_t i = 0; i < m_edge->events.size(); ++i) {
		const auto &event = m_edge->events[i];
		if (!m_fired[i] && ratio <= 1.0 - event.position) {
			m_fired[i] = true;
			m_emit(event.name);
		}
	}
}

bool PathFollower::eligible(const PathBranch &edge,
		const wpi::math::Translation2d &position,
		const Pathfinder *planner) const {
	const auto &t = edge.transition;
	const auto &end = m_target->waypoint.position;
	auto length = m_start.Distance(end);
	bool ready =
			t.kind == TransitionKind::Condition ?
					m_condition(t.condition) :
					position.Distance(end) <= t.distance
							|| (length >= 1e-6_m
									&& progress(m_start, end, position)
											> std::clamp(
													1.0
															- t.distance.value()
																	/ length.value(),
													0.0, 1.0));
	return ready
			&& (!planner
					|| planner->canAdvance(position, end,
							m_path->node(edge.targetId).waypoint.position));
}

const PathNode& PathFollower::targetForReplan(
		const wpi::math::Translation2d &position,
		const Pathfinder &planner) const {
	const auto &outgoing = m_path->outgoing(m_target->id);
	if (outgoing.size() == 1) {
		const auto &edge = m_path->branches()[outgoing.front()];
		if (edge.transition.kind == TransitionKind::Distance
				&& eligible(edge, position, &planner))
			return m_path->node(edge.targetId);
	}
	return *m_target;
}

wpi::math::ChassisVelocities PathFollower::calculate(wpi::math::Pose2d pose,
		wpi::math::ChassisVelocities speeds, const Pathfinder *planner) {
	if (m_finished)
		return {};
	auto position = pose.Translation();
	emitMarkers(position);
	for (size_t index : m_path->outgoing(m_target->id)) {
		const auto &edge = m_path->branches()[index];
		if (!eligible(edge, position, planner))
			continue;
		m_edge = &edge;
		m_start = m_target->waypoint.position;
		m_target = &m_path->node(edge.targetId);
		m_crossTrack.Reset();
		m_fired.assign(edge.events.size(), false);
		enterTarget(pose.Rotation());
		emitMarkers(position);
		break;
	}
	const auto &w = m_target->waypoint;
	auto delta = w.position - position;
	auto distance = delta.Norm();
	auto direction = delta.Angle().value_or(wpi::math::Rotation2d { });
	auto line = w.position - m_start;
	auto offset = position - m_start;
	auto closest = m_start + line * progress(m_start, w.position, position);
	auto cross = line.X() * offset.Y() - line.Y() * offset.X();
	double correction = m_crossTrack.Calculate(0,
			std::copysign(position.Distance(closest).value(), cross.value()));
	auto remaining = distance + m_path->distanceToEnd(m_target->id);
	double forward =
			distance == 0_m ?
					0.0 :
					std::clamp(m_translation.Calculate(0, remaining.value()),
							0.0, m_constraints.getMaxVelocity().value());

	m_targetHeading = m_heldHeading;
	if (w.type == WaypointType::Pose)
		m_targetHeading = w.rotation;
	if (w.type == WaypointType::PointTowards) {
		auto toTarget = w.targetPosition - position;
		if (auto bearing = toTarget.Angle()) {
			m_targetHeading = *bearing + w.rotation;
		} else {
			m_targetHeading = pose.Rotation();
		}
	}
	bool direct = w.type == WaypointType::PointTowards && w.unprofiled;
	if (!m_unprofiled && direct)
		m_directRotation.Reset();
	if (m_unprofiled && !direct)
		m_rotation.Reset(pose.Rotation().Radians(), speeds.omega);
	m_unprofiled = direct;
	double angleError = std::remainder(
			(m_targetHeading - pose.Rotation()).Radians().value(),
			2 * std::numbers::pi);
	m_finished = m_path->outgoing(m_target->id).empty()
			&& distance <= m_target->endTolerance.distance
			&& std::abs(angleError) <= m_target->endTolerance.angle.value();
	if (m_finished) {
		stop();
		return {};
	}
	double omega = 0;
	const auto maxOmega = m_constraints.getMaxAngularVelocity().value();
	const double step = (m_constraints.getMaxAngularAcceleration()
			* m_translation.GetPeriod()).value();
	if (maxOmega == 0 || step == 0) {
		m_rotation.Reset(pose.Rotation().Radians(), speeds.omega);
	} else {
		auto heading = pose.Rotation().Radians();
		auto goal = m_targetHeading.Radians();
		omega = direct ?
				m_directRotation.Calculate(heading.value(), goal.value()) :
				m_rotation.Calculate(heading, goal);
		// Both direct feedback and the PID correction on a profile can exceed the limits.
		omega = std::clamp(omega, m_previousOmega.value() - step,
				m_previousOmega.value() + step);
		omega = std::clamp(omega, -maxOmega, maxOmega);
	}
	m_previousOmega = wpi::units::radians_per_second_t { omega };
	wpi::units::meters_per_second_t vx { forward * direction.Cos()
			+ correction * direction.Sin() };
	wpi::units::meters_per_second_t vy { forward * direction.Sin()
			- correction * direction.Cos() };
	auto speedLimit = m_constraints.getMaxVelocity();
	if (std::isfinite(m_maxBrakingAcceleration.value())) {
		// Reserve one tick of travel and leave room for PID corrections below 1 m/s.
		auto travel = wpi::units::math::hypot(speeds.vx, speeds.vy)
				* m_translation.GetPeriod();
		auto brakingDistance = std::max(0_m, remaining - travel);
		auto brakingLimit = std::max(1_mps,
				wpi::units::math::sqrt(
						2.0 * m_maxBrakingAcceleration * brakingDistance));
		speedLimit = std::min(speedLimit, brakingLimit);
	}
	auto requestedSpeed = wpi::units::math::hypot(vx, vy);
	if (requestedSpeed > speedLimit) {
		double scale = speedLimit / requestedSpeed;
		vx *= scale;
		vy *= scale;
	}
	return wpi::math::ChassisVelocities { vx, vy, m_previousOmega }.ToRobotRelative(
			pose.Rotation());
}
