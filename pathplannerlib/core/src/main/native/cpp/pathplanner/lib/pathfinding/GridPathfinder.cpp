#include "pathplanner/lib/pathfinding/GridPathfinder.h"
#include <algorithm>
#include <wpi/system/Filesystem.hpp>

using namespace pathplanner;

GridPathfinder::GridPathfinder() : GridPathfinder(
		std::filesystem::path(wpi::filesystem::GetDeployDirectory())
				/ "pathplanner/navgrid.json") {
}

GridPathfinder::GridPathfinder(const std::filesystem::path &navgrid) : m_grid(
		navgrid) {
}

void GridPathfinder::setDynamicObstacles(
		const std::vector<std::pair<Point, Point>> &obstacles,
		const Point &currentRobotPos) {
	if (m_grid.setDynamicObstacles(obstacles))
		setStartPosition(currentRobotPos);
}

std::shared_ptr<PathPlannerPath> GridPathfinder::getCurrentPath(
		PathConstraints constraints, wpi::math::Rotation2d heading) {
	if (!isNewPathAvailable())
		return nullptr;
	// No active path was passed in, so any returned path is newly created and mutable.
	return std::const_pointer_cast < PathPlannerPath
			> (getPathUpdate(*m_start, nullptr, nullptr, constraints, heading,
					std::nullopt));
}

std::shared_ptr<const PathPlannerPath> GridPathfinder::getPathUpdate(
		const Point &position, std::shared_ptr<const PathPlannerPath> active,
		const PathNode *target, PathConstraints constraints,
		wpi::math::Rotation2d heading, std::optional<EndTolerance> tolerance) {
	if (!isNewPathAvailable())
		return nullptr;
	m_pending = false;
	auto points = m_grid.findPath(position, *m_goal);
	if (points.empty())
		return nullptr;
	if (active && target
			&& keepRoute(position, *active, *target, points, constraints,
					heading))
		return active;
	if (m_grid.blocked(position))
		m_escapeTarget = points.front();
	else
		m_escapeTarget.reset();
	Waypoint pose;
	pose.type = WaypointType::Pose;
	pose.rotation = heading;
	pose.constraints = constraints;
	std::vector < Waypoint > waypoints;
	waypoints.reserve(points.size());
	for (const auto &point : points) {
		pose.position = point;
		waypoints.push_back(pose);
	}
	return std::make_shared < PathPlannerPath
			> (PathPlannerPath::fromWaypoints(std::move(waypoints),
					tolerance.value_or(EndTolerance { })));
}

// Generated nodes are in travel order. Never test obstacles behind the robot.
bool GridPathfinder::keepRoute(const Point &position,
		const PathPlannerPath &active, const PathNode &target,
		const std::vector<Point> &points, const PathConstraints &constraints,
		wpi::math::Rotation2d heading) const {
	const auto &nodes = active.nodes();
	const auto &goal = nodes.back().waypoint;
	if (goal.position != points.back() || goal.type != WaypointType::Pose
			|| goal.rotation != heading || goal.constraints != constraints)
		return false;
	auto it = std::find_if(nodes.begin(), nodes.end(), [&](const auto &node) {
		return node.id == target.id;
	});
	if (it == nodes.end())
		return false;
	// Cross-track feedback can steer anywhere between the direct line and the old segment.
	const auto &end = target.waypoint.position;
	auto projected = position;
	if (it != nodes.begin()) {
		const auto &start = (it - 1)->waypoint.position;
		auto line = end - start;
		auto lengthSquared = line.X() * line.X() + line.Y() * line.Y();
		if (lengthSquared.value() > 0) {
			auto offset = position - start;
			auto dot = offset.X() * line.X() + offset.Y() * line.Y();
			projected = start
					+ line
							* std::clamp((dot / lengthSquared).value(), 0.0,
									1.0);
		}
	}
	if (!m_grid.clearTriangle(position, projected, end))
		return false;
	auto previous = end;
	for (++it; it != nodes.end(); ++it) {
		const auto &next = it->waypoint.position;
		if (!m_grid.clear(previous, next))
			return false;
		previous = next;
	}
	auto remaining = position.Distance(end) + active.distanceToEnd(target.id);
	auto candidate = 0_m;
	for (size_t i = 1; i < points.size(); ++i)
		candidate += points[i - 1].Distance(points[i]);
	return (remaining - candidate).value() + 1e-9 < m_grid.cellSize();
}

bool GridPathfinder::canAdvance(const Point &position, const Point &target,
		const Point &next) const {
	if (m_escapeTarget && target == *m_escapeTarget
			&& m_grid.cell(position) != m_grid.cell(target))
		return false;
	return m_grid.clear(position, next);
}
