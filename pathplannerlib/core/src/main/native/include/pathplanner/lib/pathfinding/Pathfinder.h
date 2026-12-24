#pragma once

#include "pathplanner/lib/path/PathConstraints.h"
#include "pathplanner/lib/path/PathPlannerPath.h"
#include <vector>
#include <utility>
#include <wpi/math/geometry/Translation2d.hpp>
#include <memory>

namespace pathplanner {
class Pathfinder {
public:
	virtual ~Pathfinder() {
	}

	/**
	 * Check whether a request is ready to consume, including a no-route result.
	 *
	 * @return True if a new path is available
	 */
	virtual bool isNewPathAvailable() = 0;

	/**
	 * Consume the latest request. Null after a positive availability check means no route.
	 *
	 * @param constraints The path constraints to use when creating the path
	 * @param goalRotation Requested heading. GridPathfinder uses it at every waypoint.
	 * @return The PathPlannerPath created from the points calculated by the pathfinder
	 */
	virtual std::shared_ptr<PathPlannerPath> getCurrentPath(
			PathConstraints constraints,
			wpi::math::Rotation2d goalRotation) = 0;

	/** Return the active path to keep following it, a new path, or null on failure. */
	virtual std::shared_ptr<const PathPlannerPath> getPathUpdate(
			const wpi::math::Translation2d&,
			std::shared_ptr<const PathPlannerPath>, const PathNode*,
			PathConstraints constraints, wpi::math::Rotation2d heading,
			std::optional<EndTolerance> tolerance) {
		auto route = getCurrentPath(constraints, heading);
		if (route && tolerance)
			return std::make_shared < PathPlannerPath
					> (route->withEndTolerance(*tolerance));
		return route;
	}

	/** Whether an early handoff from the current waypoint to the next is safe. */
	virtual bool canAdvance(const wpi::math::Translation2d&,
			const wpi::math::Translation2d&,
			const wpi::math::Translation2d&) const {
		return true;
	}

	/**
	 * Set the start position to pathfind from
	 *
	 * @param startPosition Start position on the field. If this is within an obstacle it will be
	 *     moved to the nearest non-obstacle node.
	 */
	virtual void setStartPosition(
			const wpi::math::Translation2d &startPosition) = 0;

	/**
	 * Set the goal position to pathfind to
	 *
	 * @param goalPosition Goal position on the field. If this is within an obstacle it will be moved
	 *     to the nearest non-obstacle node.
	 */
	virtual void setGoalPosition(
			const wpi::math::Translation2d &goalPosition) = 0;

	/**
	 * Set the dynamic obstacles that should be avoided while pathfinding.
	 *
	 * @param obs A List of Translation2d pairs representing obstacles. Each Translation2d represents
	 *     opposite corners of a bounding box.
	 * @param currentRobotPos The current position of the robot. This is needed to change the start
	 *     position of the path to properly avoid obstacles
	 */
	virtual void setDynamicObstacles(
			const std::vector<
					std::pair<wpi::math::Translation2d, wpi::math::Translation2d>> &obs,
			const wpi::math::Translation2d &currentRobotPos) = 0;
};
}
