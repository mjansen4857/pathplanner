#include "pathplanner/lib/pathfinding/GridPathfinder.h"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

using namespace pathplanner;

namespace {
using Point = wpi::math::Translation2d;
const auto fixtures =
		std::filesystem::path(__FILE__).parent_path().parent_path().parent_path()
				/ "resources/pathplanner/pathfinding";

Point point(const wpi::util::json &value) {
	const auto &xy = value.get_array();
	return {wpi::units::meter_t {xy[0].get_number()},
		wpi::units::meter_t {xy[1].get_number()}};
}

// Independent exhaustive search on the one-meter fixture. A shortcut may reduce this cost.
std::vector<double> dijkstra(const NavGrid &grid,
		const std::vector<Point> &centers, size_t start) {
	std::vector<double> distance(centers.size(),
			std::numeric_limits<double>::infinity());
	distance[start] = 0;
	std::vector<bool> closed(centers.size());
	while (true) {
		size_t u = centers.size();
		for (size_t i = 0; i < centers.size(); ++i) {
			if (!closed[i]
					&& (u == centers.size() || distance[i] < distance[u]))
				u = i;
		}
		if (u == centers.size() || !std::isfinite(distance[u]))
			return distance;
		closed[u] = true;
		auto a = centers[u];
		for (size_t v = 0; v < centers.size(); ++v) {
			auto b = centers[v];
			if (closed[v] || grid.blocked(b)
					|| a.Distance(b).value() > std::sqrt(2.0))
				continue;
			if (grid.blocked( { a.X(), b.Y() })
					|| grid.blocked( { b.X(), a.Y() }))
				continue;
			distance[v] = std::min(distance[v],
					distance[u] + a.Distance(b).value());
		}
	}
}
}

TEST_CASE("A star follows the shared routes") {
	NavGrid grid(fixtures / "navgrid.json");
	auto data = graph::readFile(fixtures / "routes.json");
	for (const auto &test : data.at("cases").get_array()) {
		INFO(test.at("name").get_string());
		std::vector<Point> expected;
		for (const auto &pos : test.at("path").get_array())
		expected.push_back(point(pos));
		auto actual = grid.findPath(point(test.at("start")), point(test.at("goal")));
		CHECK(actual == expected);
	}
}

TEST_CASE("Exact segment checks and updates preserve fixed obstacles") {
	NavGrid grid(fixtures / "navgrid.json");
	Point a {-3_m, 0.5_m}, b {0_m, 0.5_m};
	CHECK_FALSE(grid.clear(a, b));
	CHECK_FALSE(grid.clear(b, a));
	CHECK(grid.clear( {-3_m, 0.51_m}, {0_m, 0.51_m}));
	Point fixed {-1_m, 0_m};
	CHECK_FALSE(grid.setDynamicObstacles( { {fixed, fixed}}));
	CHECK_FALSE(grid.setDynamicObstacles( { { {5_m, 4_m}, {8_m, 6_m}}}));
	CHECK(grid.setDynamicObstacles( { { {10_m, 10_m}, {-10_m, -10_m}}}));
	CHECK(grid.findPath(a, b).empty());
	CHECK(grid.setDynamicObstacles( {}));
	CHECK(grid.blocked(fixed));
	CHECK_FALSE(grid.blocked(a));
	CHECK_FALSE(grid.setDynamicObstacles( {}));
}

TEST_CASE("Decimal cell rounding does not hide blocked edges") {
	NavGrid grid(fixtures / "fine-grid.json");
	Point bottom {0_m, -0.2_m}, left {-0.4_m, 0_m};
	grid.setDynamicObstacles( { {bottom, bottom}, {left, left}});

	// Both boundaries round slightly above 1 in grid coordinates.
	Point a {-0.3_m, -0.15_m}, b {0.3_m, -0.15_m};
	CHECK_FALSE(grid.clear(a, b));
	CHECK_FALSE(grid.clear(b, a));
	CHECK(grid.clear( {-0.3_m, -0.149999_m}, {0.3_m, -0.149999_m}));

	Point c {-0.35_m, -0.2_m}, d {-0.35_m, 0.2_m};
	CHECK_FALSE(grid.clear(c, d));
	CHECK_FALSE(grid.clear(d, c));
	CHECK(grid.clear( {-0.349999_m, -0.2_m}, {-0.349999_m, 0.2_m}));
}

TEST_CASE("Malformed navgrid falls back without retaining partial grid data") {
	NavGrid grid(fixtures / "malformed.json");
	CHECK(grid.cellSize() == 0.2);
	CHECK(grid.width() == 83);
	CHECK(grid.height() == 41);
	CHECK(grid.clear( {-2_m, 0_m}, {2_m, 0_m}));
	Point center {-5.8_m, 0_m};
	grid.setDynamicObstacles( { {center, center}});
	CHECK(grid.nearest(center).value() == Point(-5.8_m, -0.2_m));
}

TEST_CASE("Clearing a dynamic obstacle restores the originally requested goal") {
	GridPathfinder planner(fixtures / "navgrid.json");
	Point start {-3_m, 1_m}, goal {-0.1_m, 1_m};
	PathConstraints limits {1_mps, 3_rad_per_s, 4_rad_per_s_sq};
	wpi::math::Rotation2d heading {45_deg};
	planner.setStartPosition(start);
	planner.setGoalPosition(goal);
	planner.setDynamicObstacles( { {goal, goal}}, start);
	auto shifted = planner.getCurrentPath(limits, heading);
	REQUIRE(shifted);
	CHECK(shifted->nodes().back().waypoint.position == Point(-1_m, 1_m));
	CHECK(shifted->nodes().back().waypoint.rotation == heading);
	planner.setDynamicObstacles( { {goal, goal}}, start);
	CHECK_FALSE(planner.isNewPathAvailable());
	Point moved {-2_m, 1_m};
	planner.setDynamicObstacles( {}, moved);
	auto restored = planner.getCurrentPath(limits, heading);
	REQUIRE(restored);
	CHECK(restored->root().waypoint.position == moved);
	CHECK(restored->nodes().back().waypoint.position == goal);
}

TEST_CASE("Simplified routes match Dijkstra reachability and never exceed grid distance") {
	NavGrid grid(fixtures / "navgrid.json");
	std::vector<Point> centers;
	for (int i = 0; i < grid.width() * grid.height(); ++i) {
		centers.emplace_back((i % grid.width() - 3) * 1_m, (i / grid.width() - 2) * 1_m);
		REQUIRE(grid.cell(centers.back()) == i);
	}
	for (size_t start = 0; start < centers.size(); ++start) {
		if (grid.blocked(centers[start]))
		continue;
		auto distances = dijkstra(grid, centers, start);
		for (size_t goal = 0; goal < centers.size(); ++goal) {
			if (grid.blocked(centers[goal]))
			continue;
			auto path = grid.findPath(centers[start], centers[goal]);
			REQUIRE(std::isfinite(distances[goal]) == !path.empty());
			if (path.empty())
			continue;
			CHECK(path.front() == centers[start]);
			CHECK(path.back() == centers[goal]);
			double length = 0;
			for (size_t i = 1; i < path.size(); ++i) {
				CHECK(grid.clear(path[i - 1], path[i]));
				length += path[i - 1].Distance(path[i]).value();
			}
			CHECK(length <= distances[goal] + 1e-9);
		}
	}
}
