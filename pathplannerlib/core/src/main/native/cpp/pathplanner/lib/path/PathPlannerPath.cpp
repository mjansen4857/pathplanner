#include "pathplanner/lib/path/PathPlannerPath.h"
#include "pathplanner/lib/util/FlippingUtil.h"
#include <algorithm>
#include <limits>

using namespace pathplanner;

PathPlannerPath::PathPlannerPath(std::vector<PathNode> nodes,
		std::vector<PathBranch> branches) : OrderedGraph(std::move(nodes),
		std::move(branches)) {
	for (const auto &node : this->nodes()) {
		const auto &w = node.waypoint;
		const auto &t = node.endTolerance;
		if (!(t.distance >= 0_m && t.angle >= 0_rad)
				|| !std::isfinite(
						t.distance.value() + t.angle.value()
								+ w.position.Norm().value()
								+ w.targetPosition.Norm().value()
								+ w.rotation.Radians().value())) {
			throw std::invalid_argument("Invalid waypoint: " + node.id);
		}
		graph::checkNames(w.events);
	}
	for (const auto &edge : this->branches()) {
		graph::checkTransition(edge.transition, true);
		for (const auto &marker : edge.events) {
			if (graph::blank(marker.name)
					|| !(marker.position >= 0 && marker.position <= 1))
				throw std::invalid_argument(
						"Invalid event on branch " + edge.id);
		}
	}
	for (auto it = m_topologicalOrder.rbegin(); it != m_topologicalOrder.rend();
			++it) {
		const auto &node = this->nodes()[*it];
		const auto &edges = outgoing(node.id);
		auto shortest =
				edges.empty() ?
						0_m : wpi::units::meter_t {
								std::numeric_limits<double>::infinity() };
		for (auto edge : edges) {
			const auto &next = this->node(this->branches()[edge].targetId);
			auto length = node.waypoint.position.Distance(
					next.waypoint.position);
			shortest = std::min(shortest, length + distanceToEnd(next.id));
		}
		m_distancesToEnd.emplace(node.id, shortest);
	}
}

PathPlannerPath PathPlannerPath::fromJson(const wpi::util::json &json) {
	graph::checkVersion(json);
	std::vector < PathNode > nodes;
	std::vector < PathBranch > branches;
	for (const auto &n : json.at("nodes").get_array()) {
		const auto &w = n.at("waypoint");
		Waypoint waypoint;
		waypoint.position = graph::position(w.at("position"));
		waypoint.events = graph::events(w);
		const auto &type = w.at("type").get_string();
		if (type == "pose") {
			waypoint.type = WaypointType::Pose;
			waypoint.rotation = wpi::math::Rotation2d { wpi::units::radian_t {
					w.at("rotation").at("value").get_number() } };
		} else if (type == "pointTowards") {
			waypoint.type = WaypointType::PointTowards;
			waypoint.targetPosition = graph::position(w.at("targetPosition"));
			if (w.contains("rotationOffset"))
				waypoint.rotation = wpi::math::Rotation2d {
						wpi::units::degree_t {
								w.at("rotationOffset").get_number() } };
			waypoint.unprofiled = w.contains("unprofiled")
					&& w.at("unprofiled").get_bool();
		} else if (type != "translation")
			throw std::invalid_argument("Unknown waypoint type: " + type);
		auto maxVelocity = waypoint.constraints.getMaxVelocity();
		auto maxAngularVelocity = waypoint.constraints.getMaxAngularVelocity();
		auto maxAngularAcceleration =
				waypoint.constraints.getMaxAngularAcceleration();
		if (w.contains("maxVelocity"))
			maxVelocity = wpi::units::meters_per_second_t {
					w.at("maxVelocity").get_number() };
		if (w.contains("maxAngularVelocity"))
			maxAngularVelocity = wpi::units::degrees_per_second_t { w.at(
					"maxAngularVelocity").get_number() };
		if (w.contains("maxAngularAcceleration"))
			maxAngularAcceleration = wpi::units::degrees_per_second_squared_t {
					w.at("maxAngularAcceleration").get_number() };
		waypoint.constraints = { maxVelocity, maxAngularVelocity,
				maxAngularAcceleration };
		const auto &t = n.at("endTolerance");
		nodes.push_back( { n.at("id").get_string(), std::move(waypoint), {
				wpi::units::meter_t { t.at("distanceMeters").get_number() },
				wpi::units::degree_t { t.at("angleDegrees").get_number() } } });
	}
	for (const auto &b : json.at("branches").get_array()) {
		std::vector < BranchEvent > events;
		if (b.contains("events")) {
			for (const auto &ev : b.at("events").get_array())
				events.push_back(
						{ ev.at("name").get_string(),
								ev.at("position").get_number() });
		}
		branches.push_back(
				{ b.at("id").get_string(), b.at("sourceId").get_string(), b.at(
						"targetId").get_string(), graph::transition(
						b.at("transition"), true), std::move(events) });
	}
	return {std::move(nodes), std::move(branches)};
}

PathPlannerPath PathPlannerPath::fromFile(const std::filesystem::path &file) {
	try {
		return fromJson(graph::readFile(file));
	} catch (const std::exception &error) {
		throw std::runtime_error(file.string() + ": " + error.what());
	}
}

std::shared_ptr<PathPlannerPath> PathPlannerPath::fromPathFile(
		const std::string &name) {
	return std::make_shared < PathPlannerPath
			> (fromFile(graph::deployFile(name, true)));
}

PathPlannerPath PathPlannerPath::fromWaypoints(std::vector<Waypoint> waypoints,
		wpi::units::meter_t handoffDistance) {
	return fromWaypoints(std::move(waypoints), handoffDistance, { });
}

PathPlannerPath PathPlannerPath::fromWaypoints(std::vector<Waypoint> waypoints,
		EndTolerance tolerance) {
	return fromWaypoints(std::move(waypoints), 0.25_m, tolerance);
}

PathPlannerPath PathPlannerPath::fromWaypoints(std::vector<Waypoint> waypoints,
		wpi::units::meter_t handoffDistance, EndTolerance tolerance) {
	std::vector < PathNode > nodes;
	std::vector < PathBranch > edges;
	nodes.reserve(waypoints.size());
	if (!waypoints.empty())
		edges.reserve(waypoints.size() - 1);
	const auto handoff = Transition::within(handoffDistance);
	graph::checkTransition(handoff, true);
	for (auto &waypoint : waypoints) {
		std::string id = std::to_string(nodes.size());
		if (!nodes.empty())
			edges.push_back(
					{ "edge-" + id, nodes.back().id, id, handoff, { } });
		nodes.push_back( { id, std::move(waypoint) });
	}
	if (!nodes.empty())
		nodes.back().endTolerance = tolerance;
	return {std::move(nodes), std::move(edges)};
}

PathPlannerPath PathPlannerPath::fromPositions(
		const std::vector<wpi::math::Translation2d> &positions,
		wpi::math::Rotation2d endRotation, const PathConstraints &constraints) {
	return fromPositions(positions, endRotation, constraints, { });
}

PathPlannerPath PathPlannerPath::fromPositions(
		const std::vector<wpi::math::Translation2d> &positions,
		wpi::math::Rotation2d endRotation, const PathConstraints &constraints,
		EndTolerance tolerance) {
	std::vector < Waypoint > points;
	points.reserve(positions.size());
	for (auto position : positions) {
		Waypoint waypoint;
		waypoint.position = position;
		waypoint.constraints = constraints;
		points.push_back(waypoint);
	}
	if (!points.empty()) {
		points.back().type = WaypointType::Pose;
		points.back().rotation = endRotation;
	}
	return fromWaypoints(std::move(points), tolerance);
}

PathPlannerPath PathPlannerPath::withEndTolerance(
		EndTolerance tolerance) const {
	auto updated = nodes();
	for (auto &node : updated) {
		if (outgoing(node.id).empty())
			node.endTolerance = tolerance;
	}
	return {std::move(updated), branches()};
}

PathPlannerPath PathPlannerPath::flipPath() const {
	auto flipped = nodes();
	for (auto &node : flipped) {
		auto &w = node.waypoint;
		w.position = FlippingUtil::flipFieldPosition(w.position);
		if (w.type == WaypointType::Pose)
			w.rotation = FlippingUtil::flipFieldRotation(w.rotation);
		if (w.type == WaypointType::PointTowards) {
			w.targetPosition = FlippingUtil::flipFieldPosition(
					w.targetPosition);
			if (FlippingUtil::symmetryType == FlippingUtil::kMirrored)
				w.rotation = -w.rotation;
		}
	}
	return {std::move(flipped), branches()};
}
