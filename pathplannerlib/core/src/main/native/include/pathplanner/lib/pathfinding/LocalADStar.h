#pragma once

#include "pathplanner/lib/pathfinding/Pathfinder.h"
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <atomic>
#include <condition_variable>
#include <thread>
#include <wpi/util/mutex.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <optional>
#include <filesystem>

namespace pathplanner {
class GridPosition {
public:
	int x;
	int y;

	constexpr GridPosition() : x(0), y(0) {
	}

	constexpr GridPosition(const int xPos, const int yPos) : x(xPos), y(yPos) {
	}

	constexpr bool operator==(const GridPosition &other) const {
		return x == other.x && y == other.y;
	}
};
}

namespace std {
template<>
struct hash<pathplanner::GridPosition> {
	size_t operator()(const pathplanner::GridPosition &gridPos) const {
		return ((hash<int>()(gridPos.x) ^ ((hash<int>()(gridPos.y) << 1) >> 1)));
	}
};
}

namespace pathplanner {
class LocalADStar: public Pathfinder {
public:
	LocalADStar();
	explicit LocalADStar(const std::filesystem::path &navgrid);

	~LocalADStar() override {
		{
			std::scoped_lock lock { requestMutex };
			stopping = true;
		}
		workRequested.notify_one();
		if (planningThread.joinable())
			planningThread.join();
	}

	inline bool isNewPathAvailable() override {
		return newPathAvailable;
	}

	std::shared_ptr<PathPlannerPath> getCurrentPath(PathConstraints constraints,
			wpi::math::Rotation2d goalRotation) override;

	void setStartPosition(const wpi::math::Translation2d &start) override;

	void setGoalPosition(const wpi::math::Translation2d &goal) override;

	void setDynamicObstacles(
			const std::vector<
					std::pair<wpi::math::Translation2d, wpi::math::Translation2d>> &obs,
			const wpi::math::Translation2d &currentRobotPos) override;

	inline GridPosition getGridPos(const wpi::math::Translation2d &pos) {
		// Keep a one-cell border so requests outside the grid can be rejected and
		// obstacle rectangles can still be clipped against the field.
		auto index = [this](double value, int count) {
			if (!std::isfinite(value))
				return -1;
			return static_cast<int>(std::clamp(
					std::floor(value / nodeSize + count * 0.5), -1.0,
					static_cast<double>(count)));
		};
		return {index(pos.X().value(), nodesX), index(pos.Y().value(), nodesY)};
	}

private:
	const double EPS = 2.5;

	double nodeSize;

	int nodesX;
	int nodesY;

	std::unordered_map<GridPosition, double> g;
	std::unordered_map<GridPosition, double> rhs;
	std::unordered_map<GridPosition, std::pair<double, double>> open;
	std::unordered_map<GridPosition, std::pair<double, double>> incons;
	std::unordered_set<GridPosition> closed;
	std::unordered_set<GridPosition> staticObstacles;
	std::unordered_set<GridPosition> dynamicObstacles;
	std::unordered_set<GridPosition> requestObstacles;

	GridPosition requestStart;
	wpi::math::Translation2d requestRealStartPos;
	GridPosition requestGoal;
	wpi::math::Translation2d requestRealGoalPos;

	double eps;

	std::thread planningThread;
	wpi::util::mutex pathMutex;
	wpi::util::mutex requestMutex;
	std::condition_variable_any workRequested;

	bool requestMinor;
	bool requestMajor;
	bool requestReset;
	std::atomic_bool newPathAvailable;
	bool stopping { false };
	size_t generation = 0;

	std::vector<wpi::math::Translation2d> currentWaypoints;

	void runThread();

	void doWork(size_t workGeneration, const bool needsReset,
			const bool doMinor, const bool doMajor, const GridPosition &sStart,
			const GridPosition &sGoal,
			const wpi::math::Translation2d &realStartPos,
			const wpi::math::Translation2d &realGoalPos,
			const std::unordered_set<GridPosition> &obstacles);

	GridPosition findClosestNonObstacle(const GridPosition &pos,
			const std::unordered_set<GridPosition> &obstacles);

	std::vector<GridPosition> extractPath(const GridPosition &sStart,
			const GridPosition &sGoal,
			const std::unordered_set<GridPosition> &obstacles);

	std::vector<wpi::math::Translation2d> createWaypoints(
			const std::vector<GridPosition> &path,
			const wpi::math::Translation2d &realStartPos,
			const wpi::math::Translation2d &realGoalPos,
			const std::unordered_set<GridPosition> &obstacles);

	bool walkable(const GridPosition &s1, const GridPosition &s2,
			const std::unordered_set<GridPosition> &obstacles);

	void reset(const GridPosition &sStart, const GridPosition &sGoal);

	void computeOrImprovePath(const GridPosition &sStart,
			const GridPosition &sGoal,
			const std::unordered_set<GridPosition> &obstacles);

	void updateState(const GridPosition &s, const GridPosition &sStart,
			const GridPosition &sGoal,
			const std::unordered_set<GridPosition> &obstacles);

	inline double cost(const GridPosition &sStart, const GridPosition &sGoal,
			const std::unordered_set<GridPosition> &obstacles) {
		if (isCollision(sStart, sGoal, obstacles)) {
			return std::numeric_limits<double>::infinity();
		}
		return heuristic(sStart, sGoal);
	}

	bool isCollision(const GridPosition &sStart, const GridPosition &sEnd,
			const std::unordered_set<GridPosition> &obstacles);

	std::unordered_set<GridPosition> getOpenNeighbors(const GridPosition &s,
			const std::unordered_set<GridPosition> &obstacles);

	std::unordered_set<GridPosition> getAllNeighbors(const GridPosition &s);

	std::pair<double, double> key(const GridPosition &s,
			const GridPosition &sStart);

	std::optional<std::pair<GridPosition, std::pair<double, double>>> topKey();

	inline double heuristic(const GridPosition &sStart,
			const GridPosition &sGoal) {
		return std::hypot(sGoal.x - sStart.x, sGoal.y - sStart.y);
	}

	constexpr int comparePair(const std::pair<double, double> &a,
			const std::pair<double, double> &b) {
		int first = compareDouble(a.first, b.first);
		if (first == 0) {
			return compareDouble(a.second, b.second);
		} else {
			return first;
		}
	}

	constexpr int compareDouble(const double a, const double b) {
		if (a < b) {
			return -1;
		} else if (a > b) {
			return 1;
		}
		return 0;
	}

	inline wpi::math::Translation2d gridPosToTranslation2d(
			const GridPosition &pos) {
		return wpi::math::Translation2d(
				wpi::units::meter_t { (pos.x + 0.5 - nodesX * 0.5) * nodeSize },
				wpi::units::meter_t { (pos.y + 0.5 - nodesY * 0.5) * nodeSize });
	}
};
}
