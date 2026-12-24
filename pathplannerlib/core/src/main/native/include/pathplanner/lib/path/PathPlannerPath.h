#pragma once

#include "pathplanner/lib/graph/Graph.h"
#include "pathplanner/lib/path/PathConstraints.h"
#include <memory>

namespace pathplanner {
class PathBuilder;
struct BranchStart;

enum class WaypointType {
	Translation, Pose, PointTowards
};

struct Waypoint {
	bool operator==(const Waypoint&) const = default;
	WaypointType type = WaypointType::Translation;
	wpi::math::Translation2d position;
	wpi::math::Rotation2d rotation; // Pose heading or point-towards offset.
	wpi::math::Translation2d targetPosition;
	bool unprofiled = false;
	PathConstraints constraints { 3_mps, 540_deg_per_s, 720_deg_per_s_sq };
	std::vector<std::string> events;
};
struct EndTolerance {
	bool operator==(const EndTolerance&) const = default;
	wpi::units::meter_t distance = 0.1_m;
	wpi::units::radian_t angle = 2_deg;
};
struct PathNode {
	bool operator==(const PathNode&) const = default;
	static PathNode translation(wpi::units::meter_t x, wpi::units::meter_t y);
	static PathNode pose(wpi::units::meter_t x, wpi::units::meter_t y,
			wpi::math::Rotation2d heading);
	static PathNode pointTowards(wpi::units::meter_t x, wpi::units::meter_t y,
			wpi::math::Translation2d target, wpi::math::Rotation2d offset = { },
			bool unprofiled = false);
	PathNode withConstraints(PathConstraints constraints) const;
	PathNode withMaxVelocity(wpi::units::meters_per_second_t velocity) const;
	PathNode withEventOnTarget(std::string name) const;
	PathNode withEndTolerance(wpi::units::meter_t distance,
			wpi::units::radian_t angle) const;

	std::string id;
	Waypoint waypoint;
	EndTolerance endTolerance { };
};
struct BranchEvent {
	std::string name;
	double position;
};
struct PathBranch {
	static BranchStart from(PathNode source);
	std::string id, sourceId, targetId;
	Transition transition;
	std::vector<BranchEvent> events;
};

class PathPlannerPath: public graph::OrderedGraph<PathNode, PathBranch> {
public:
	static PathBuilder startAt(PathNode root);
	PathPlannerPath(std::vector<PathNode> nodes,
			std::vector<PathBranch> branches);
	static PathPlannerPath fromJson(const wpi::util::json &json);
	static PathPlannerPath fromFile(const std::filesystem::path &file);
	static std::shared_ptr<PathPlannerPath> fromPathFile(
			const std::string &name);
	/** Build a linear waypoint graph with a distance handoff between each pair. */
	static PathPlannerPath fromWaypoints(std::vector<Waypoint> waypoints,
			wpi::units::meter_t handoffDistance = 0.25_m);
	/** Use the default 0.25 m handoff and a custom final pose tolerance. */
	static PathPlannerPath fromWaypoints(std::vector<Waypoint> waypoints,
			EndTolerance tolerance);
	/** Set intermediate handoffs and final pose tolerance independently. */
	static PathPlannerPath fromWaypoints(std::vector<Waypoint> waypoints,
			wpi::units::meter_t handoffDistance, EndTolerance tolerance);
	static PathPlannerPath fromPositions(
			const std::vector<wpi::math::Translation2d> &positions,
			wpi::math::Rotation2d endRotation,
			const PathConstraints &constraints);
	static PathPlannerPath fromPositions(
			const std::vector<wpi::math::Translation2d> &positions,
			wpi::math::Rotation2d endRotation,
			const PathConstraints &constraints, EndTolerance tolerance);
	/** Copy this path with the given pose tolerance at every terminal waypoint. */
	PathPlannerPath withEndTolerance(EndTolerance tolerance) const;
	PathPlannerPath flipPath() const;
	/** Shortest distance along directed branches from this waypoint to any leaf. */
	wpi::units::meter_t distanceToEnd(const std::string &nodeId) const {
		return m_distancesToEnd.at(nodeId);
	}

private:
	std::unordered_map<std::string, wpi::units::meter_t> m_distancesToEnd;
};

struct BranchStart {
	PathNode source;
	PathBuilder to(PathNode target) const;
};

/** Fluent waypoint chain. Branches retain insertion order and may share destinations. */
class PathBuilder {
public:
	explicit PathBuilder(PathNode root);
	/** handoffDistance applies when leaving the appended waypoint. */
	PathBuilder& withWaypoint(PathNode waypoint,
			std::optional<wpi::units::meter_t> handoffDistance = std::nullopt);
	/** Attach a snapshot of another chain without moving the tail of this chain. */
	PathBuilder& withBranch(const PathBuilder &branch);
	/** Set the transition or append an event on the last segment of this chain. */
	PathBuilder& withCondition(std::string name);
	PathBuilder& withHandoffDistance(wpi::units::meter_t distance);
	PathBuilder& withEventAt(double fraction, std::string name);
	std::shared_ptr<PathPlannerPath> build() const;

private:
	struct Segment {
		PathNode from, to;
		std::optional<wpi::units::meter_t> exitDistance;
		std::optional<Transition> transition;
		std::vector<BranchEvent> events;
	};
	Segment& lastSegment();
	PathNode m_root;
	std::vector<Segment> m_segments;
	std::optional<size_t> m_last;
};
}
