#include "pathplanner/lib/pathfinding/LocalADStar.h"
#include <cmath>
#include <wpi/system/Filesystem.hpp>
#include <wpi/util/MemoryBuffer.hpp>
#include <wpi/util/json.hpp>
#include <wpi/system/Errors.hpp>
#include <queue>

using namespace pathplanner;

LocalADStar::LocalADStar() : LocalADStar(
		std::filesystem::path(wpi::filesystem::GetDeployDirectory())
				/ "pathplanner/navgrid.json") {
}

LocalADStar::LocalADStar(const std::filesystem::path &navgrid) : nodeSize(0.2), nodesX(
		static_cast<int>(std::ceil(16.54 / nodeSize))), nodesY(
		static_cast<int>(std::ceil(8.02 / nodeSize))), eps(EPS), requestMinor(
		true), requestMajor(true), requestReset(true), newPathAvailable(false) {
	if (auto buffer = wpi::util::MemoryBuffer::GetFile(navgrid.string())) {
		try {
			auto chars = buffer.value()->GetCharBuffer();
			auto document = wpi::util::json::parse_or_throw(std::string_view {
					chars.data(), chars.size() });
			const double size = document.at("nodeSizeMeters").get_number();
			const auto &field = document.at("field_size");
			const double width = field.at("x").get_number(), height = field.at(
					"y").get_number();
			const auto &rows = document.at("grid").get_array();
			if (!(size > 0 && width > 0 && height > 0)
					|| !std::isfinite(size + width + height) || rows.empty()
					|| rows.size() != std::ceil(height / size))
				throw std::invalid_argument("Invalid navgrid dimensions");
			std::unordered_set < GridPosition > obstacles;
			for (size_t row = 0; row < rows.size(); ++row) {
				const auto &cells = rows[row].get_array();
				if (cells.empty() || cells.size() != std::ceil(width / size))
					throw std::invalid_argument("Invalid navgrid row");
				for (size_t col = 0; col < cells.size(); ++col) {
					if (cells[col].get_bool())
						obstacles.emplace(col, row);
				}
			}
			staticObstacles = std::move(obstacles);
			nodeSize = size;
			nodesX = static_cast<int>(std::ceil(width / size));
			nodesY = static_cast<int>(rows.size());
		} catch (const std::exception&) {
			// A malformed navgrid uses the default empty field.
		}
	}
	requestObstacles = staticObstacles;
	requestStart = findClosestNonObstacle(getGridPos(requestRealStartPos),
			requestObstacles);
	requestGoal = requestStart;
	planningThread = std::thread([this] {
		runThread();
	});
}

void LocalADStar::runThread() {
	bool needsReset = false;
	while (true) {
		size_t workGeneration;
		bool reset, minor, major;
		GridPosition start, goal;
		wpi::math::Translation2d realStart, realGoal;
		std::unordered_set < GridPosition > obstacles;
		{
			std::unique_lock lock { requestMutex };
			workRequested.wait(lock, [this] {
				return stopping || requestReset || requestMinor || requestMajor;
			});
			if (stopping)
				return;
			reset = requestReset;
			minor = requestMinor;
			major = requestMajor;
			workGeneration = generation;
			start = requestStart;
			realStart = requestRealStartPos;
			goal = requestGoal;
			realGoal = requestRealGoalPos;
			obstacles = requestObstacles;
			requestReset = requestMinor = false;
			if ((!minor && eps - 0.5 <= 1) || start.x < 0 || goal.x < 0)
				requestMajor = false;
		}

		if (start.x >= 0 && goal.x >= 0) {
			try {
				doWork(workGeneration, needsReset || reset, minor, major, start,
						goal, realStart, realGoal, obstacles);
				needsReset = false;
				continue;
			} catch (const std::exception&) {
				// Discard this search. Start with clean search state on the next request.
			}
		}
		needsReset = true;
		std::scoped_lock lock { pathMutex, requestMutex };
		if (generation == workGeneration) {
			currentWaypoints.clear();
			newPathAvailable = true;
			requestMajor = false;
		}
	}
}

void LocalADStar::doWork(size_t workGeneration, const bool needsReset,
		const bool doMinor, const bool doMajor, const GridPosition &sStart,
		const GridPosition &sGoal, const wpi::math::Translation2d &realStartPos,
		const wpi::math::Translation2d &realGoalPos,
		const std::unordered_set<GridPosition> &obstacles) {
	if (needsReset) {
		reset(sStart, sGoal);
	}

	if (doMinor) {
		computeOrImprovePath(sStart, sGoal, obstacles);
		std::vector < GridPosition > pathPositions = extractPath(sStart, sGoal,
				obstacles);
		std::vector < wpi::math::Translation2d > waypoints = createWaypoints(
				pathPositions, realStartPos, realGoalPos, obstacles);

		{
			std::scoped_lock lock { pathMutex, requestMutex };
			if (generation != workGeneration)
				return;
			newPathAvailable = true;

			currentWaypoints = waypoints;
		}
	} else if (doMajor) {
		if (eps > 1.0) {
			eps -= 0.5;
			open.insert(incons.begin(), incons.end());

			for (auto entry : open) {
				open[entry.first] = key(entry.first, sStart);
			}
			closed.clear();
			computeOrImprovePath(sStart, sGoal, obstacles);
			std::vector < GridPosition > pathPositions = extractPath(sStart,
					sGoal, obstacles);
			std::vector < wpi::math::Translation2d > waypoints =
					createWaypoints(pathPositions, realStartPos, realGoalPos,
							obstacles);

			{
				std::scoped_lock lock { pathMutex, requestMutex };
				if (generation != workGeneration)
					return;
				newPathAvailable = true;

				currentWaypoints = waypoints;
			}
		}
	}
}

std::shared_ptr<PathPlannerPath> LocalADStar::getCurrentPath(
		PathConstraints constraints, wpi::math::Rotation2d goalRotation) {
	std::vector < wpi::math::Translation2d > waypoints;

	{
		std::scoped_lock lock { pathMutex };
		if (!newPathAvailable.exchange(false))
			return nullptr;
		waypoints = currentWaypoints;
	}

	if (waypoints.size() < 2) {
		// Not enough points to make a path
		return nullptr;
	}

	return std::make_shared < PathPlannerPath
			> (PathPlannerPath::fromPositions(waypoints, goalRotation,
					constraints));
}

void LocalADStar::setStartPosition(const wpi::math::Translation2d &start) {
	std::scoped_lock lock { requestMutex };
	GridPosition startPos = findClosestNonObstacle(getGridPos(start),
			requestObstacles);

	if (startPos != requestStart || start != requestRealStartPos) {
		++generation;
		workRequested.notify_one();
		if (requestStart.x < 0)
			requestReset = true;
		requestStart = startPos;
		requestRealStartPos = start;

		requestMinor = true;
		newPathAvailable = false;
	}
}

void LocalADStar::setGoalPosition(const wpi::math::Translation2d &goal) {
	std::scoped_lock lock { requestMutex };
	requestGoal = findClosestNonObstacle(getGridPos(goal), requestObstacles);
	requestRealGoalPos = goal;
	++generation;
	workRequested.notify_one();
	requestMinor = requestMajor = requestReset = true;
	newPathAvailable = false;
}

GridPosition LocalADStar::findClosestNonObstacle(const GridPosition &pos,
		const std::unordered_set<GridPosition> &obstacles) {
	if (pos.x < 0 || pos.x >= nodesX || pos.y < 0 || pos.y >= nodesY)
		return {-1, -1};
	std::unordered_set < GridPosition > visited { pos };
	std::queue < GridPosition > pending;
	pending.push(pos);
	while (!pending.empty()) {
		auto cell = pending.front();
		pending.pop();
		if (!obstacles.contains(cell))
			return cell;
		for (auto neighbor : getAllNeighbors(cell)) {
			if (visited.insert(neighbor).second)
				pending.push(neighbor);
		}
	}
	return {-1, -1};
}

void LocalADStar::setDynamicObstacles(
		const std::vector<
				std::pair<wpi::math::Translation2d, wpi::math::Translation2d>> &obs,
		const wpi::math::Translation2d &currentRobotPos) {
	std::unordered_set < GridPosition > newObs;

	for (const auto &obstacle : obs) {
		GridPosition gridPos1 = getGridPos(obstacle.first);
		GridPosition gridPos2 = getGridPos(obstacle.second);

		int minX = std::max(0, std::min(gridPos1.x, gridPos2.x));
		int maxX = std::min(nodesX - 1, std::max(gridPos1.x, gridPos2.x));

		int minY = std::max(0, std::min(gridPos1.y, gridPos2.y));
		int maxY = std::min(nodesY - 1, std::max(gridPos1.y, gridPos2.y));

		for (int x = minX; x <= maxX; x++) {
			for (int y = minY; y <= maxY; y++) {
				newObs.emplace(x, y);
			}
		}
	}

	std::scoped_lock lock { requestMutex };
	if (newObs == dynamicObstacles)
		return;
	dynamicObstacles = std::move(newObs);
	requestObstacles = staticObstacles;
	requestObstacles.insert(dynamicObstacles.begin(), dynamicObstacles.end());
	requestStart = findClosestNonObstacle(getGridPos(currentRobotPos),
			requestObstacles);
	requestRealStartPos = currentRobotPos;
	requestGoal = findClosestNonObstacle(getGridPos(requestRealGoalPos),
			requestObstacles);
	++generation;
	workRequested.notify_one();
	newPathAvailable = false;
	requestMinor = requestMajor = requestReset = true;
}

std::vector<GridPosition> LocalADStar::extractPath(const GridPosition &sStart,
		const GridPosition &sGoal,
		const std::unordered_set<GridPosition> &obstacles) {
	std::vector < GridPosition > path;
	std::unordered_set < GridPosition > visited;
	auto cell = sStart;
	while (visited.insert(cell).second) {
		path.push_back(cell);
		if (cell == sGoal)
			return path;
		double bestCost = std::numeric_limits<double>::infinity();
		std::optional < GridPosition > best;
		for (auto neighbor : getOpenNeighbors(cell, obstacles)) {
			double score = cost(cell, neighbor, obstacles) + g.at(neighbor);
			if (!visited.contains(neighbor) && score < bestCost) {
				bestCost = score;
				best = neighbor;
			}
		}
		if (!best)
			break;
		cell = *best;
	}
	return {};
}

std::vector<wpi::math::Translation2d> LocalADStar::createWaypoints(
		const std::vector<GridPosition> &path,
		const wpi::math::Translation2d &realStartPos,
		const wpi::math::Translation2d &realGoalPos,
		const std::unordered_set<GridPosition> &obstacles) {
	if (path.empty()) {
		return std::vector<wpi::math::Translation2d>();
	}

	std::vector < GridPosition > simplifiedPath;
	simplifiedPath.push_back(path[0]);
	for (size_t i = 1; i < path.size() - 1; i++) {
		if (!walkable(simplifiedPath[simplifiedPath.size() - 1], path[i + 1],
				obstacles)) {
			simplifiedPath.push_back(path[i]);
		}
	}
	simplifiedPath.push_back(path[path.size() - 1]);

	std::vector < wpi::math::Translation2d > fieldPosPath;
	for (const GridPosition &pos : simplifiedPath) {
		fieldPosPath.push_back(gridPosToTranslation2d(pos));
	}

	if (fieldPosPath.size() < 2) {
		return std::vector<wpi::math::Translation2d>();
	}

	// Replace start and end positions with their real positions
	fieldPosPath[0] = realStartPos;
	if (getGridPos(realGoalPos) == path.back())
		fieldPosPath.back() = realGoalPos;

	return fieldPosPath;
}

bool LocalADStar::walkable(const GridPosition &s1, const GridPosition &s2,
		const std::unordered_set<GridPosition> &obstacles) {
	int x0 = s1.x;
	int y0 = s1.y;
	int x1 = s2.x;
	int y1 = s2.y;

	int dx = std::abs(x1 - x0);
	int dy = std::abs(y1 - y0);
	int x = x0;
	int y = y0;
	int n = 1 + dx + dy;
	int xInc = (x1 > x0) ? 1 : -1;
	int yInc = (y1 > y0) ? 1 : -1;
	int error = dx - dy;
	dx *= 2;
	dy *= 2;

	for (; n > 0; n--) {
		if (obstacles.contains(GridPosition(x, y))) {
			return false;
		}

		if (x == x1 && y == y1)
			return true;
		if (error > 0) {
			x += xInc;
			error -= dy;
		} else if (error < 0) {
			y += yInc;
			error += dx;
		} else {
			if (isCollision( { x, y }, { x + xInc, y + yInc }, obstacles))
				return false;
			x += xInc;
			y += yInc;
			error -= dy;
			error += dx;
			n--;
		}
	}

	return true;
}

void LocalADStar::reset(const GridPosition &sStart, const GridPosition &sGoal) {
	g.clear();
	rhs.clear();
	open.clear();
	incons.clear();
	closed.clear();

	for (int x = 0; x < nodesX; x++) {
		for (int y = 0; y < nodesY; y++) {
			g[GridPosition(x, y)] = std::numeric_limits<double>::infinity();
			rhs[GridPosition(x, y)] = std::numeric_limits<double>::infinity();
		}
	}

	rhs[sGoal] = 0.0;

	eps = EPS;

	open[sGoal] = key(sGoal, sStart);
}

void LocalADStar::computeOrImprovePath(const GridPosition &sStart,
		const GridPosition &sGoal,
		const std::unordered_set<GridPosition> &obstacles) {
	while (true) {
		auto svOpt = topKey();
		if (!svOpt.has_value()) {
			break;
		}
		auto sv = svOpt.value();
		auto s = sv.first;
		auto v = sv.second;

		if (comparePair(v, key(sStart, sStart)) >= 0
				&& rhs.at(sStart) == g.at(sStart)) {
			break;
		}

		open.erase(s);

		if (g.at(s) > rhs.at(s)) {
			g[s] = rhs.at(s);
			closed.emplace(s);

			for (const GridPosition &sn : getOpenNeighbors(s, obstacles)) {
				updateState(sn, sStart, sGoal, obstacles);
			}
		} else {
			g[s] = std::numeric_limits<double>::infinity();
			for (const GridPosition &sn : getOpenNeighbors(s, obstacles)) {
				updateState(sn, sStart, sGoal, obstacles);
			}
			updateState(s, sStart, sGoal, obstacles);
		}
	}
}

void LocalADStar::updateState(const GridPosition &s, const GridPosition &sStart,
		const GridPosition &sGoal,
		const std::unordered_set<GridPosition> &obstacles) {
	if (s != sGoal) {
		rhs[s] = std::numeric_limits<double>::infinity();

		for (const GridPosition &x : getOpenNeighbors(s, obstacles)) {
			rhs[s] = std::min(rhs.at(s), g.at(x) + cost(s, x, obstacles));
		}
	}

	open.erase(s);

	if (g.at(s) != rhs.at(s)) {
		if (!closed.contains(s)) {
			open[s] = key(s, sStart);
		} else {
			incons[s] = std::pair<double, double>(0.0, 0.0);
		}
	}
}

bool LocalADStar::isCollision(const GridPosition &sStart,
		const GridPosition &sEnd,
		const std::unordered_set<GridPosition> &obstacles) {
	if (obstacles.contains(sStart) || obstacles.contains(sEnd)) {
		return true;
	}

	if (sStart.x != sEnd.x && sStart.y != sEnd.y) {
		GridPosition s1;
		GridPosition s2;

		if (sEnd.x - sStart.x == sStart.y - sEnd.y) {
			s1 = GridPosition(std::min(sStart.x, sEnd.x),
					std::min(sStart.y, sEnd.y));
			s2 = GridPosition(std::max(sStart.x, sEnd.x),
					std::max(sStart.y, sEnd.y));
		} else {
			s1 = GridPosition(std::min(sStart.x, sEnd.x),
					std::max(sStart.y, sEnd.y));
			s2 = GridPosition(std::max(sStart.x, sEnd.x),
					std::min(sStart.y, sEnd.y));
		}

		return obstacles.contains(s1) || obstacles.contains(s2);
	}

	return false;
}

std::unordered_set<GridPosition> LocalADStar::getOpenNeighbors(
		const GridPosition &s,
		const std::unordered_set<GridPosition> &obstacles) {
	std::unordered_set < GridPosition > ret;

	for (int xMove = -1; xMove <= 1; xMove++) {
		for (int yMove = -1; yMove <= 1; yMove++) {
			GridPosition sNext = GridPosition(s.x + xMove, s.y + yMove);
			if (!obstacles.contains(sNext) && sNext.x >= 0 && sNext.x < nodesX
					&& sNext.y >= 0 && sNext.y < nodesY) {
				ret.emplace(sNext);
			}
		}
	}
	return ret;
}

std::unordered_set<GridPosition> LocalADStar::getAllNeighbors(
		const GridPosition &s) {
	std::unordered_set < GridPosition > ret;

	for (int xMove = -1; xMove <= 1; xMove++) {
		for (int yMove = -1; yMove <= 1; yMove++) {
			GridPosition sNext = GridPosition(s.x + xMove, s.y + yMove);
			if (sNext.x >= 0 && sNext.x < nodesX && sNext.y >= 0
					&& sNext.y < nodesY) {
				ret.emplace(sNext);
			}
		}
	}
	return ret;
}

std::pair<double, double> LocalADStar::key(const GridPosition &s,
		const GridPosition &sStart) {
	if (g.at(s) > rhs.at(s)) {
		return std::pair<double, double>(rhs.at(s) + eps * heuristic(sStart, s),
				rhs.at(s));
	} else {
		return std::pair<double, double>(g.at(s) + heuristic(sStart, s),
				g.at(s));
	}
}

std::optional<std::pair<GridPosition, std::pair<double, double>>> LocalADStar::topKey() {
	std::optional < std::pair<GridPosition, std::pair<double, double>> > min =
			std::nullopt;

	for (auto entry : open) {
		if (!min || comparePair(entry.second, min.value().second) < 0) {
			min = entry;
		}
	}

	return min;
}
