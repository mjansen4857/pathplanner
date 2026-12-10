#pragma once

#include "pathplanner/lib/graph/Graph.h"
#include "pathplanner/lib/path/PathConstraints.h"
#include <memory>

namespace pathplanner {
enum class WaypointType {
	Translation, Pose, PointTowards
};

struct Waypoint {
	WaypointType type = WaypointType::Translation;
	wpi::math::Translation2d position;
	wpi::math::Rotation2d rotation; // Pose heading or point-towards offset.
	wpi::math::Translation2d targetPosition;
	bool unprofiled = false;
	wpi::units::meters_per_second_t maxVelocity = 3_mps;
	wpi::units::radians_per_second_t maxAngularVelocity = 540_deg_per_s;
	wpi::units::radians_per_second_squared_t maxAngularAcceleration =
			720_deg_per_s_sq;
	std::vector<std::string> events;
};
struct EndTolerance {
	wpi::units::meter_t distance = 0.1_m;
	wpi::units::radian_t angle = 2_deg;
};
struct PathNode {
	std::string id;
	Waypoint waypoint;
	EndTolerance endTolerance { };
};
struct BranchEvent {
	std::string name;
	double position;
};
struct PathBranch {
	std::string id, sourceId, targetId;
	Transition transition;
	std::vector<BranchEvent> events;
};

class PathPlannerPath: public graph::OrderedGraph<PathNode, PathBranch> {
public:
	PathPlannerPath(std::vector<PathNode> nodes,
			std::vector<PathBranch> branches);
	static PathPlannerPath fromJson(const wpi::util::json &json);
	static PathPlannerPath fromFile(const std::filesystem::path &file);
	static std::shared_ptr<PathPlannerPath> fromPathFile(
			const std::string &name);
	/** Build a linear waypoint graph with a distance handoff between each pair. */
	static PathPlannerPath fromWaypoints(std::vector<Waypoint> waypoints,
			wpi::units::meter_t handoffDistance = 0.25_m);
	static PathPlannerPath fromPositions(
			const std::vector<wpi::math::Translation2d> &positions,
			wpi::math::Rotation2d endRotation,
			const PathConstraints &constraints);
	PathPlannerPath flipPath() const;
	/** Shortest distance along directed branches from this waypoint to any leaf. */
	wpi::units::meter_t distanceToEnd(const std::string &nodeId) const {
		return m_distancesToEnd.at(nodeId);
	}

private:
	std::unordered_map<std::string, wpi::units::meter_t> m_distancesToEnd;
};
}
