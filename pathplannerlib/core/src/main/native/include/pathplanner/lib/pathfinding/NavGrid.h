#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <utility>
#include <vector>
#include <wpi/math/geometry/Translation2d.hpp>

namespace pathplanner {
/** Field-centered occupancy grid and reusable search state for a single planner. */
class NavGrid {
	using Point = wpi::math::Translation2d;
public:
	explicit NavGrid(const std::filesystem::path &file);
	int width() const {
		return m_width;
	}
	int height() const {
		return m_height;
	}
	double cellSize() const {
		return m_size;
	}
	int cell(const Point &pos) const;
	bool blocked(const Point &pos) const;
	bool clear(const Point &a, const Point &b) const;
	bool clearTriangle(const Point &a, const Point &b, const Point &c) const;
	std::optional<Point> nearest(const Point &pos) const;
	/** Replace dynamic obstacles. Returns true if combined occupancy changed. */
	bool setDynamicObstacles(
			const std::vector<std::pair<Point, Point>> &obstacles);
	std::vector<Point> findPath(const Point &start, const Point &goal);

private:
	double m_size;
	int m_width, m_height;
	std::vector<std::uint8_t> m_fixed, m_occupied, m_updated;
	// Heap entries are cell IDs. Slots are zero until discovered and -1 once closed.
	std::vector<int> m_heap, m_slot, m_parent;
	int m_heapSize = 0;
	std::vector<std::int64_t> m_cost, m_estimate;

	void load(const std::filesystem::path &file);
	double gridX(const Point &pos) const;
	double gridY(const Point &pos) const;
	Point center(int id) const;
	bool clear(double x0, double y0, double x1, double y1) const;
	bool search(int start, int goal);
	bool before(int a, int b) const;
	void place(int index, int id);
	void offer(int id, int from, std::int64_t g, std::int64_t f);
	int pop();
};
}
