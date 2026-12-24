#include "pathplanner/lib/pathfinding/NavGrid.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <wpi/util/MemoryBuffer.hpp>
#include <wpi/util/json.hpp>

using namespace pathplanner;

NavGrid::NavGrid(const std::filesystem::path &file) {
	load(file);
	m_occupied = m_fixed;
	m_updated.resize(m_fixed.size());
	m_heap.resize(m_fixed.size() + 1);
	m_slot.resize(m_fixed.size());
	m_parent.resize(m_fixed.size());
	m_cost.resize(m_fixed.size());
	m_estimate.resize(m_fixed.size());
}

void NavGrid::load(const std::filesystem::path &file) {
	if (auto buffer = wpi::util::MemoryBuffer::GetFile(file.string())) {
		try {
			auto chars = buffer.value()->GetCharBuffer();
			auto document = wpi::util::json::parse_or_throw(std::string_view {
					chars.data(), chars.size() });
			double size = document.at("nodeSizeMeters").get_number();
			const auto &field = document.at("field_size");
			double width = field.at("x").get_number();
			double height = field.at("y").get_number();
			const auto &rows = document.at("grid").get_array();
			if (!(size > 0 && width > 0 && height > 0)
					|| !std::isfinite(size + width + height) || rows.empty()
					|| rows.size() != std::ceil(height / size))
				throw std::invalid_argument("Invalid navgrid dimensions");
			auto cols = rows[0].get_array().size();
			if (cols == 0 || cols != std::ceil(width / size)
					|| cols
							> (std::numeric_limits<int>::max() - 1)
									/ rows.size())
				throw std::invalid_argument("Invalid navgrid columns");
			std::vector < std::uint8_t > cells;
			cells.reserve(cols * rows.size());
			for (const auto &row : rows) {
				const auto &values = row.get_array();
				if (values.size() != cols)
					throw std::invalid_argument("Invalid navgrid row");
				for (const auto &value : values)
					cells.push_back(value.get_bool());
			}
			m_fixed = std::move(cells);
			m_size = size;
			m_width = static_cast<int>(cols);
			m_height = static_cast<int>(rows.size());
			return;
		} catch (const std::exception&) {
			// A malformed file falls back to the same empty grid as a missing one.
		}
	}
	m_size = 0.2;
	m_width = static_cast<int>(std::ceil(16.54 / m_size));
	m_height = static_cast<int>(std::ceil(8.02 / m_size));
	m_fixed.resize(m_width * m_height);
}

namespace {
double gridCoordinate(double meters, double size, int count) {
	double value = meters / size + count * 0.5;
	// Decimal cell sizes can put an exact boundary a few ulps to either side of a grid line.
	double line = std::round(value);
	if (std::abs(value - line)
			<= 4 * std::numeric_limits<double>::epsilon() * count)
		value = line;
	// The positive field boundary belongs to the last cell on an unpadded grid.
	return value == count ? std::nextafter(value, 0.0) : value;
}

double cross(double ax, double ay, double bx, double by, double x, double y) {
	return (bx - ax) * (y - ay) - (by - ay) * (x - ax);
}
}

double NavGrid::gridX(const Point &pos) const {
	return gridCoordinate(pos.X().value(), m_size, m_width);
}

double NavGrid::gridY(const Point &pos) const {
	return gridCoordinate(pos.Y().value(), m_size, m_height);
}

int NavGrid::cell(const Point &pos) const {
	double x = gridX(pos), y = gridY(pos);
	if (!(x >= 0 && x < m_width && y >= 0 && y < m_height))
		return -1;
	return static_cast<int>(y) * m_width + static_cast<int>(x);
}

NavGrid::Point NavGrid::center(int id) const {
	return {wpi::units::meter_t {(id % m_width + 0.5 - m_width * 0.5) * m_size},
		wpi::units::meter_t {(id / m_width + 0.5 - m_height * 0.5) * m_size}};
}

bool NavGrid::blocked(const Point &pos) const {
	int id = cell(pos);
	return id < 0 || m_occupied[id];
}

bool NavGrid::setDynamicObstacles(
		const std::vector<std::pair<Point, Point>> &obstacles) {
	m_updated = m_fixed;
	// Keep an out-of-bounds cell on each side until the rectangle has been clipped.
	auto index = [](double value, int count) {
		return static_cast<int>(std::clamp(std::floor(value), -1.0,
				static_cast<double>(count)));
	};
	for (const auto& [a, b] : obstacles) {
		double ax = gridX(a), ay = gridY(a), bx = gridX(b), by = gridY(b);
		if (std::isnan(ax) || std::isnan(ay) || std::isnan(bx)
				|| std::isnan(by))
			continue;
		int x0 = std::max(0, index(std::min(ax, bx), m_width));
		int x1 = std::min(m_width - 1, index(std::max(ax, bx), m_width));
		int y0 = std::max(0, index(std::min(ay, by), m_height));
		int y1 = std::min(m_height - 1, index(std::max(ay, by), m_height));
		if (x0 > x1)
			continue;
		for (int y = y0; y <= y1; ++y) {
			auto row = m_updated.begin() + y * m_width;
			std::fill(row + x0, row + x1 + 1, 1);
		}
	}
	if (m_updated == m_occupied)
		return false;
	m_occupied.swap(m_updated);
	return true;
}

std::optional<NavGrid::Point> NavGrid::nearest(const Point &pos) const {
	int id = cell(pos);
	if (id < 0)
		return std::nullopt;
	if (!m_occupied[id])
		return pos;
	// Keep the first free center in row order in case of a tie.
	double x = gridX(pos), y = gridY(pos);
	double best = std::numeric_limits<double>::infinity();
	// Dividing by a decimal cell size can shift exact ties by a few floating-point units.
	double roundoff = 4 * std::numeric_limits<double>::epsilon()
			* std::max(m_width, m_height);
	int chosen = -1;
	for (int row = 0; row < m_height; ++row) {
		double dy = row + 0.5 - y;
		if (dy * dy >= best)
			continue;
		for (int col = 0; col < m_width; ++col) {
			int candidate = row * m_width + col;
			if (m_occupied[candidate])
				continue;
			double dx = col + 0.5 - x;
			double distance = dx * dx + dy * dy;
			if (distance + roundoff * (std::abs(dx) + std::abs(dy)) < best) {
				chosen = candidate;
				best = distance;
			}
		}
	}
	if (chosen < 0)
		return std::nullopt;
	return center(chosen);
}

bool NavGrid::clear(const Point &a, const Point &b) const {
	return !blocked(a) && !blocked(b)
			&& clear(gridX(a), gridY(a), gridX(b), gridY(b));
}

bool NavGrid::clearTriangle(const Point &a, const Point &b,
		const Point &c) const {
	if (blocked(a) || blocked(b) || blocked(c))
		return false;
	double ax = gridX(a), ay = gridY(a);
	double bx = gridX(b), by = gridY(b);
	double cx = gridX(c), cy = gridY(c);
	if (!clear(ax, ay, cx, cy))
		return false;
	if ((ax == bx && ay == by) || (bx == cx && by == cy))
		return true;
	if (!clear(ax, ay, bx, by) || !clear(bx, by, cx, cy))
		return false;

	// The edges catch every partially covered cell. A fully enclosed cell needs at least
	// one square unit of area and its center lies on the inner side of all three edges.
	double twiceArea = cross(ax, ay, bx, by, cx, cy);
	if (std::abs(twiceArea) < 2)
		return true;
	int x0 = static_cast<int>(std::ceil(std::min( { ax, bx, cx })));
	int x1 = static_cast<int>(std::max( { ax, bx, cx }));
	int y0 = static_cast<int>(std::ceil(std::min( { ay, by, cy })));
	int y1 = static_cast<int>(std::max( { ay, by, cy }));
	for (int y = y0; y < y1; ++y) {
		for (int x = x0; x < x1; ++x) {
			if (!m_occupied[y * m_width + x])
				continue;
			if (twiceArea * cross(ax, ay, bx, by, x + 0.5, y + 0.5) >= 0
					&& twiceArea * cross(bx, by, cx, cy, x + 0.5, y + 0.5) >= 0
					&& twiceArea * cross(cx, cy, ax, ay, x + 0.5, y + 0.5) >= 0)
				return false;
		}
	}
	return true;
}

// Traverse grid lines in crossing order, using the actual endpoints in cell units.
bool NavGrid::clear(double x0, double y0, double x1, double y1) const {
	int x = static_cast<int>(x0), y = static_cast<int>(y0);
	int endX = static_cast<int>(x1), endY = static_cast<int>(y1);
	int sx = (endX > x) - (endX < x);
	int sy = (endY > y) - (endY < y);
	double dx = std::abs(x1 - x0), dy = std::abs(y1 - y0);
	double epsilon = 1e-12 * (dx + dy);
	bool alongXEdge = dx == 0 && x0 == x && x > 0 && dy != 0;
	bool alongYEdge = dy == 0 && y0 == y && y > 0 && dx != 0;
	while (true) {
		int id = y * m_width + x;
		if (m_occupied[id] || (alongXEdge && m_occupied[id - 1])
				|| (alongYEdge && m_occupied[id - m_width]))
			return false;
		if (x == endX && y == endY)
			return true;
		if (x == endX) {
			y += sy;
		} else if (y == endY) {
			x += sx;
		} else {
			// Compare distances to the next grid lines without dividing by the segment lengths.
			double tx = (sx > 0 ? x + 1 - x0 : x0 - x) * dy;
			double ty = (sy > 0 ? y + 1 - y0 : y0 - y) * dx;
			if (tx + epsilon < ty) {
				x += sx;
			} else if (ty + epsilon < tx) {
				y += sy;
			} else {
				// Passing a corner requires both adjoining cells to be free.
				if (m_occupied[id + sx] || m_occupied[id + sy * m_width])
					return false;
				x += sx;
				y += sy;
			}
		}
	}
}

std::vector<NavGrid::Point> NavGrid::findPath(const Point &start,
		const Point &goal) {
	auto a = nearest(start);
	auto b = nearest(goal);
	if (!a || !b)
		return {};
	// A stationary turn needs only the pose. An escape still needs a guarded first waypoint.
	if (start.X().value() == b->X().value()
			&& start.Y().value() == b->Y().value())
		return {*b};
	if (clear(*a, *b))
		return {*a, *b};
	int from = cell(*a), to = cell(*b);
	if (!search(from, to))
		return {};

	// Reuse the idle heap as a reverse path. Keep endpoint cell centers available as fallbacks:
	// a shortcut from the true start or to the true goal can clip an otherwise clear corner.
	int count = 0;
	for (int id = to; id >= 0; id = m_parent[id])
		m_heap[count++] = id;
	std::vector < Point > points;
	points.reserve(count + 2);
	points.push_back(*a);
	double x = gridX(*a), y = gridY(*a);
	for (int i = count - 2; i >= -1; --i) {
		double nextX = i < 0 ? gridX(*b) : m_heap[i] % m_width + 0.5;
		double nextY = i < 0 ? gridY(*b) : m_heap[i] / m_width + 0.5;
		if (!clear(x, y, nextX, nextY)) {
			int corner = m_heap[i + 1];
			points.push_back(center(corner));
			x = corner % m_width + 0.5;
			y = corner / m_width + 0.5;
		}
	}
	points.push_back(*b);
	return points;
}

bool NavGrid::search(int start, int goal) {
	// Fixed point costs keep heap ordering reproducible in Java and C++.
	constexpr std::int64_t straight = 1'000'000;
	constexpr std::int64_t diagonal = 1'414'214;
	std::fill(m_slot.begin(), m_slot.end(), 0);
	m_heapSize = 0;
	int gx = goal % m_width, gy = goal / m_width;
	offer(start, -1, 0, 0);
	while (m_heapSize > 0) {
		int current = pop();
		if (current == goal)
			return true;
		int x = current % m_width, y = current / m_width;
		for (int ny = std::max(0, y - 1); ny <= std::min(m_height - 1, y + 1);
				++ny) {
			for (int nx = std::max(0, x - 1);
					nx <= std::min(m_width - 1, x + 1); ++nx) {
				int next = ny * m_width + nx;
				if (m_occupied[next] || m_slot[next] < 0)
					continue;
				bool isDiagonal = x != nx && y != ny;
				if (isDiagonal
						&& (m_occupied[y * m_width + nx]
								|| m_occupied[ny * m_width + x]))
					continue;
				auto g = m_cost[current] + (isDiagonal ? diagonal : straight);
				if (m_slot[next] > 0 && g >= m_cost[next])
					continue;
				int dx = std::abs(nx - gx), dy = std::abs(ny - gy);
				auto h = straight * std::max(dx, dy)
						+ (diagonal - straight) * std::min(dx, dy);
				offer(next, current, g, g + h);
			}
		}
	}
	return false;
}

bool NavGrid::before(int a, int b) const {
	if (m_estimate[a] != m_estimate[b])
		return m_estimate[a] < m_estimate[b];
	if (m_cost[a] != m_cost[b])
		return m_cost[a] > m_cost[b];
	return a < b;
}

void NavGrid::place(int index, int id) {
	m_heap[index] = id;
	m_slot[id] = index;
}

// Insert a cell or decrease its priority key in place.
void NavGrid::offer(int id, int from, std::int64_t g, std::int64_t f) {
	m_parent[id] = from;
	m_cost[id] = g;
	m_estimate[id] = f;
	int i = m_slot[id] == 0 ? ++m_heapSize : m_slot[id];
	while (i > 1 && before(id, m_heap[i / 2])) {
		place(i, m_heap[i / 2]);
		i /= 2;
	}
	place(i, id);
}

int NavGrid::pop() {
	int first = m_heap[1];
	m_slot[first] = -1;
	int last = m_heap[m_heapSize--];
	if (m_heapSize > 0) {
		int i = 1;
		while (i <= m_heapSize / 2) {
			int child = i * 2;
			if (child < m_heapSize && before(m_heap[child + 1], m_heap[child]))
				++child;
			if (!before(m_heap[child], last))
				break;
			place(i, m_heap[child]);
			i = child;
		}
		place(i, last);
	}
	return first;
}
