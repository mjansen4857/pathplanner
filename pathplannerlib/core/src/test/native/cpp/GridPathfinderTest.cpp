#include "pathplanner/lib/pathfinding/GridPathfinder.h"
#include <catch2/catch_test_macros.hpp>

using namespace pathplanner;
using Point = wpi::math::Translation2d;

TEST_CASE("Obstacle updates compare only the remaining route from the measured position") {
	// A missing grid selects the empty field with 0.2 m cells.
	GridPathfinder planner {"missing-navgrid.json"};
	const Point start {-2_m, 0_m}, goal {2_m, 0_m};
	const PathConstraints limits {2_mps, 3_rad_per_s, 4_rad_per_s_sq};
	const EndTolerance tolerance {0.01_m, 1_deg};
	const wpi::math::Rotation2d heading {45_deg};
	planner.setStartPosition(start);
	planner.setGoalPosition(goal);
	auto direct = planner.getPathUpdate(start, nullptr, nullptr, limits, heading, tolerance);
	REQUIRE(direct);
	REQUIRE(direct->nodes().size() == 2);
	const auto *target = &direct->nodes().back();

	SECTION("Changing only the constraints replaces every waypoint limit") {
		const PathConstraints updated {1_mps, 3_rad_per_s, 4_rad_per_s_sq};
		planner.setGoalPosition(goal);
		auto replacement = planner.getPathUpdate(start, direct, target, updated,
				heading, tolerance);
		REQUIRE(replacement);
		REQUIRE(replacement != direct);
		for (const auto &node : replacement->nodes())
			CHECK(node.waypoint.constraints == updated);
	}

	SECTION("Changing only the heading replaces every pose on the route") {
		const wpi::math::Rotation2d nextHeading {-90_deg};
		planner.setGoalPosition(goal);
		auto replacement = planner.getPathUpdate(start, direct, target, limits,
				nextHeading, tolerance);
		REQUIRE(replacement);
		REQUIRE(replacement != direct);
		for (const auto &node : replacement->nodes()) {
			CHECK(node.waypoint.type == WaypointType::Pose);
			CHECK(node.waypoint.rotation == nextHeading);
		}
	}

	SECTION("A blocked segment requires a detour but a negligible shortcut keeps it") {
		const Point center {0_m, 0_m};
		planner.setDynamicObstacles( { {center, center}}, start);
		auto detour = planner.getPathUpdate(start, direct, target, limits, heading, tolerance);
		REQUIRE(detour);
		REQUIRE(detour != direct);
		REQUIRE(detour->nodes().size() >= 3);
		for (const auto &node : detour->nodes()) {
			CHECK(node.waypoint.type == WaypointType::Pose);
			CHECK(node.waypoint.rotation == heading);
			CHECK(node.waypoint.constraints == limits);
		}
		CHECK(detour->branches().back().transition.distance == 0.25_m);
		auto extra = detour->distanceToEnd(detour->root().id) - start.Distance(goal);
		REQUIRE(extra > 0_m);
		REQUIRE(extra < 0.2_m);
		planner.setDynamicObstacles( {}, start);
		CHECK(planner.getPathUpdate(start, detour, &detour->nodes().at(1),
						limits, heading, tolerance) == detour);
	}

	SECTION("Clearing a tall obstacle opens a meaningful shortcut") {
		const Point moved {-1_m, 0_m};
		planner.setDynamicObstacles( { { {0_m, -1_m}, {0_m, 1_m}}}, start);
		auto detour = planner.getPathUpdate(moved, direct, target, limits, heading, tolerance);
		REQUIRE(detour);
		CHECK(detour->root().waypoint.position == moved);
		REQUIRE(detour->distanceToEnd(detour->root().id) > moved.Distance(goal) + 0.2_m);
		planner.setDynamicObstacles( {}, moved);
		auto shortcut = planner.getPathUpdate(moved, detour, &detour->nodes().at(1),
				limits, heading, tolerance);
		REQUIRE(shortcut);
		CHECK(shortcut != detour);
		CHECK(shortcut->nodes().size() == 2);
		CHECK(shortcut->nodes().back().waypoint.rotation == heading);
		CHECK(shortcut->nodes().back().endTolerance == tolerance);
	}

	SECTION("Avoid steering back onto a newly blocked centerline after lateral drift") {
		const Point moved {0_m, 0.2_m}, obstacle {0.8_m, 0_m};
		planner.setDynamicObstacles( { {obstacle, obstacle}}, moved);
		auto replacement = planner.getPathUpdate(moved, direct, target, limits, heading, tolerance);
		REQUIRE(replacement);
		CHECK(replacement != direct);
		CHECK(replacement->root().waypoint.position == moved);
		CHECK(replacement->nodes().size() == 2);
	}

	SECTION("Check the area swept by cross-track correction after drift") {
		const Point moved {0.05_m, 1_m};
		// Within the bounding box, but above the line from the measured pose to the goal.
		const Point outside {1.6_m, 0.4_m};
		planner.setDynamicObstacles( { {outside, outside}}, moved);
		CHECK(planner.getPathUpdate(moved, direct, target, limits, heading, tolerance) == direct);

		// Both routes are clear. One cell is inside the triangle and one straddles its x = 0.05 edge.
		for (auto obstacle : {Point {0.6_m, 0.4_m}, Point {0_m, 0.4_m}}) {
			planner.setDynamicObstacles( { {obstacle, obstacle}}, moved);
			auto replacement = planner.getPathUpdate(moved, direct, target, limits, heading, tolerance);
			REQUIRE(replacement);
			CHECK(replacement != direct);
			CHECK(replacement->root().waypoint.position == moved);
			CHECK(replacement->nodes().size() == 2);
		}
	}

	SECTION("Switch at exactly one cell of savings") {
		for (auto offset : {0.09999_m, 0.1_m}) {
			auto active = std::make_shared<PathPlannerPath>(PathPlannerPath::fromPositions(
							{	start, {-2_m - offset, 0_m}, goal}, heading, limits, tolerance));
			planner.setStartPosition(start);
			auto result = planner.getPathUpdate(start, active, &active->nodes().at(1),
					limits, heading, tolerance);
			REQUIRE(result);
			CHECK((result == active) == (offset < 0.1_m));
		}
	}

	SECTION("A change behind the robot preserves the follower's active path") {
		const Point moved {1_m, 0_m};
		planner.setDynamicObstacles( { { {0_m, -1_m}, {0_m, 1_m}}}, moved);
		CHECK(planner.getPathUpdate(moved, direct, target, limits, heading, tolerance) == direct);
	}

	SECTION("A blocked later segment forces replanning while the active segment is clear") {
		auto active = std::make_shared<PathPlannerPath>(PathPlannerPath::fromPositions(
						{	start, {-1_m, 0_m}, {1_m, 0_m}, goal}, heading, limits, tolerance));
		const Point center {0_m, 0_m};
		planner.setDynamicObstacles( { {center, center}}, start);
		auto replacement = planner.getPathUpdate(start, active, &active->nodes().at(1),
				limits, heading, tolerance);
		REQUIRE(replacement);
		CHECK(replacement != active);
		CHECK(replacement->distanceToEnd(replacement->root().id) > start.Distance(goal));
	}

	SECTION("A cleared goal takes priority even when it extends the route") {
		const Point requested {1.92_m, 0_m};
		planner.setGoalPosition(requested);
		planner.setDynamicObstacles( { {requested, requested}}, start);
		auto shifted = planner.getPathUpdate(start, nullptr, nullptr, limits, heading, tolerance);
		REQUIRE(shifted);
		CHECK(shifted->nodes().back().waypoint.position == Point(1.8_m, 0_m));
		planner.setDynamicObstacles( {}, start);
		auto restored = planner.getPathUpdate(start, shifted, &shifted->nodes().back(),
				limits, heading, tolerance);
		REQUIRE(restored);
		CHECK(restored->nodes().back().waypoint.position == requested);
	}

	SECTION("An impenetrable wall invalidates the route and consumes the update") {
		planner.setDynamicObstacles( { { {0_m, -5_m}, {0_m, 5_m}}}, start);
		REQUIRE(planner.isNewPathAvailable());
		CHECK_FALSE(planner.getPathUpdate(start, direct, target, limits, heading, tolerance));
		CHECK_FALSE(planner.isNewPathAvailable());
	}
}
