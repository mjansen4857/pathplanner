#pragma once
#include "pathplanner/lib/pathfinding/GridPathfinder.h"
#include <algorithm>
#include <functional>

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
/** Compatibility name for the synchronous grid pathfinder. */
class [[deprecated("Use GridPathfinder")]] LocalADStar: public GridPathfinder {
public:
	using GridPathfinder::GridPathfinder;
	inline GridPosition getGridPos(const wpi::math::Translation2d &pos) {
		// Keep a one-cell border so requests outside the grid can be rejected and
		// obstacle rectangles can still be clipped against the field.
		auto index = [this](double value, int count) {
			if (!std::isfinite(value))
				return -1;
			return static_cast<int>(std::clamp(
					std::floor(value / m_grid.cellSize() + count * 0.5), -1.0,
					static_cast<double>(count)));
		};
		return {index(pos.X().value(), m_grid.width()), index(pos.Y().value(), m_grid.height())};
	}

};
}
