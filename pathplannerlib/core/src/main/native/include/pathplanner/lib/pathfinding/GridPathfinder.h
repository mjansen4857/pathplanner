#pragma once

#include "pathplanner/lib/pathfinding/Pathfinder.h"
#include "pathplanner/lib/pathfinding/NavGrid.h"

namespace pathplanner {
/**
 * Single-threaded A* on the GUI navgrid. Setters coalesce into one search when
 * the latest request is consumed. Call these methods on the robot thread.
 */
class GridPathfinder: public Pathfinder {
	using Point = wpi::math::Translation2d;
public:
	GridPathfinder();
	explicit GridPathfinder(const std::filesystem::path &navgrid);

	bool isNewPathAvailable() override {
		return m_pending && m_start && m_goal;
	}
	void setStartPosition(const Point &position) override {
		m_start = position;
		m_pending = true;
	}
	void setGoalPosition(const Point &position) override {
		m_goal = position;
		m_pending = true;
	}
	void setDynamicObstacles(
			const std::vector<std::pair<Point, Point>> &obstacles,
			const Point &currentRobotPos) override;
	std::shared_ptr<PathPlannerPath> getCurrentPath(PathConstraints constraints,
			wpi::math::Rotation2d heading) override;
	std::shared_ptr<const PathPlannerPath> getPathUpdate(const Point &position,
			std::shared_ptr<const PathPlannerPath> active,
			const PathNode *target, PathConstraints constraints,
			wpi::math::Rotation2d heading,
			std::optional<EndTolerance> tolerance) override;
	bool canAdvance(const Point &position, const Point &target,
			const Point &next) const override;

protected:
	NavGrid m_grid;
private:
	std::optional<Point> m_start, m_goal, m_escapeTarget;
	bool m_pending = false;
	bool keepRoute(const Point &position, const PathPlannerPath &active,
			const PathNode &target, const std::vector<Point> &points,
			const PathConstraints &constraints,
			wpi::math::Rotation2d heading) const;
};
}
