#include "pathplanner/lib/path/PathPlannerPath.h"
#include <atomic>
#include <cstdint>

using namespace pathplanner;

namespace {
std::string newId() {
	static std::atomic<uint64_t> next { 0 };
	return "generated-"
			+ std::to_string(next.fetch_add(1, std::memory_order_relaxed));
}
}

PathNode PathNode::translation(wpi::units::meter_t x, wpi::units::meter_t y) {
	Waypoint waypoint;
	waypoint.position = { x, y };
	return {newId(), std::move(waypoint), {}};
}

PathNode PathNode::pose(wpi::units::meter_t x, wpi::units::meter_t y,
		wpi::math::Rotation2d heading) {
	auto node = translation(x, y);
	node.waypoint.type = WaypointType::Pose;
	node.waypoint.rotation = heading;
	return node;
}

PathNode PathNode::pointTowards(wpi::units::meter_t x, wpi::units::meter_t y,
		wpi::math::Translation2d target, wpi::math::Rotation2d offset,
		bool unprofiled) {
	auto node = translation(x, y);
	node.waypoint.type = WaypointType::PointTowards;
	node.waypoint.targetPosition = target;
	node.waypoint.rotation = offset;
	node.waypoint.unprofiled = unprofiled;
	return node;
}

PathNode PathNode::withConstraints(PathConstraints constraints) const {
	auto node = *this;
	node.waypoint.constraints = constraints;
	return node;
}

PathNode PathNode::withMaxVelocity(
		wpi::units::meters_per_second_t velocity) const {
	return withConstraints(
			{ velocity, waypoint.constraints.getMaxAngularVelocity(),
					waypoint.constraints.getMaxAngularAcceleration() });
}

PathNode PathNode::withEventOnTarget(std::string name) const {
	auto node = *this;
	node.waypoint.events.push_back(std::move(name));
	return node;
}

PathNode PathNode::withEndTolerance(wpi::units::meter_t distance,
		wpi::units::radian_t angle) const {
	auto node = *this;
	node.endTolerance = { distance, angle };
	return node;
}

BranchStart PathBranch::from(PathNode source) {
	return {std::move(source)};
}

PathBuilder BranchStart::to(PathNode target) const {
	PathBuilder builder(source);
	builder.withWaypoint(std::move(target));
	return builder;
}

PathBuilder PathPlannerPath::startAt(PathNode root) {
	return PathBuilder(std::move(root));
}

PathBuilder::PathBuilder(PathNode root) : m_root(std::move(root)) {
}

PathBuilder& PathBuilder::withWaypoint(PathNode waypoint,
		std::optional<wpi::units::meter_t> handoffDistance) {
	if (handoffDistance)
		graph::checkTransition(Transition::within(*handoffDistance), true);
	auto &from = m_last ? m_segments[*m_last].to : m_root;
	m_segments.push_back( { from, std::move(waypoint), handoffDistance,
			std::nullopt, { } });
	m_last = m_segments.size() - 1;
	return *this;
}

PathBuilder& PathBuilder::withBranch(const PathBuilder &branch) {
	if (this == &branch || branch.m_segments.empty())
		throw std::invalid_argument(
				"Expected a separate branch with a destination");
	m_segments.insert(m_segments.end(), branch.m_segments.begin(),
			branch.m_segments.end());
	return *this;
}

PathBuilder::Segment& PathBuilder::lastSegment() {
	if (!m_last)
		throw std::logic_error("Add a destination before configuring a branch");
	return m_segments[*m_last];
}

PathBuilder& PathBuilder::withCondition(std::string name) {
	lastSegment().transition = Transition::when(std::move(name));
	return *this;
}

PathBuilder& PathBuilder::withHandoffDistance(wpi::units::meter_t distance) {
	lastSegment().transition = Transition::within(distance);
	return *this;
}

PathBuilder& PathBuilder::withEventAt(double fraction, std::string name) {
	lastSegment().events.push_back( { std::move(name), fraction });
	return *this;
}

std::shared_ptr<PathPlannerPath> PathBuilder::build() const {
	std::vector < PathNode > nodes;
	std::unordered_map < std::string, size_t > indices;
	std::unordered_map < std::string, wpi::units::meter_t > handoffs;
	auto addNode = [&](const PathNode &node) {
		auto [it, added] = indices.emplace(node.id, nodes.size());
		if (added)
			nodes.push_back(node);
		else if (nodes[it->second] != node)
			throw std::invalid_argument(
					"Conflicting definitions for waypoint " + node.id);
	};
	addNode(m_root);
	for (const auto &s : m_segments) {
		addNode(s.from);
		addNode(s.to);
		if (s.exitDistance) {
			auto [it, added] = handoffs.emplace(s.to.id, *s.exitDistance);
			if (!added && it->second != *s.exitDistance)
				throw std::invalid_argument(
						"Conflicting handoff distances for " + s.to.id);
		}
	}
	std::vector < PathBranch > edges;
	size_t edgeNumber = 0;
	for (const auto &s : m_segments) {
		auto distance = handoffs.find(s.from.id);
		auto transition = s.transition.value_or(
				Transition::within(
						distance == handoffs.end() ?
								0.25_m : distance->second));
		std::string id;
		do {
			id = "branch-" + std::to_string(edgeNumber++);
		} while (indices.contains(id));
		edges.push_back(
				{ std::move(id), s.from.id, s.to.id, std::move(transition),
						s.events });
	}
	auto path = std::make_shared < PathPlannerPath
			> (std::move(nodes), std::move(edges));
	if (path->root().id != m_root.id)
		throw std::invalid_argument("A branch leads into the start waypoint");
	return path;
}
