#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>
#include "pathplanner/lib/controllers/PathFollower.h"
#include "pathplanner/lib/graph/AutoGraph.h"
#include "pathplanner/lib/pathfinding/GridPathfinder.h"

using namespace pathplanner;

namespace {
const auto fixtures =
		std::filesystem::path(__FILE__).parent_path().parent_path().parent_path()
				/ "resources/pathplanner";

}

TEST_CASE("Constraints accept zero and reject negative and nonfinite limits") {
	CHECK_NOTHROW(PathConstraints(0_mps, 0_rad_per_s, 0_rad_per_s_sq));
	CHECK_THROWS_AS(PathConstraints(-1_mps, 1_rad_per_s, 1_rad_per_s_sq),
			std::invalid_argument);
	CHECK_THROWS_AS(PathConstraints(1_mps, wpi::units::radians_per_second_t {
						std::numeric_limits<double>::infinity()}, 1_rad_per_s_sq), std::invalid_argument);
	CHECK_THROWS_AS(PathConstraints(1_mps, 1_rad_per_s,
					wpi::units::radians_per_second_squared_t {std::numeric_limits<double>::quiet_NaN()}),
			std::invalid_argument);
}

TEST_CASE("Manual paths use each waypoint's limits across handoffs") {
	auto start = PathNode::translation(1_m, 0_m)
	.withConstraints( {4_mps, 1_rad_per_s, 15_rad_per_s_sq});
	auto next = PathNode::pointTowards(3_m, 0_m, {1_m, 2_m}, {}, true)
	.withConstraints( {3_mps, 2_rad_per_s, 1_rad_per_s_sq})
	.withMaxVelocity(0.5_mps);
	auto path = PathPlannerPath::startAt(start).withWaypoint(next).build();
	CHECK(path->flipPath().root().waypoint.constraints == start.waypoint.constraints);
	PathFollower follow(path, {}, {}, [](auto&) {return false;}, [](auto&) {});
	CHECK(follow.path() == path);
	CHECK(follow.activeConstraints() == start.waypoint.constraints);
	auto demand = follow.calculate( {0_m, 1_m, {}}, {});
	CHECK(std::hypot(demand.vx.value(), demand.vy.value()) == Catch::Approx(4));
	demand = follow.calculate( {1_m, 0_m, {}}, {});
	CHECK(follow.activeConstraints() == PathConstraints(0.5_mps, 2_rad_per_s, 1_rad_per_s_sq));
	CHECK(demand.vx.value() == Catch::Approx(0.5));
	CHECK(demand.omega.value() == Catch::Approx(0.02));
	for (int i = 0; i < 110; ++i)
	demand = follow.calculate( {1_m, 0_m, {}}, {});
	CHECK(demand.omega.value() == Catch::Approx(2));
}

TEST_CASE("Linear paths check both end tolerances independently of the handoff") {
	const EndTolerance tolerance {0.01_m, 1_deg};
	auto path = std::make_shared<PathPlannerPath>(PathPlannerPath::fromWaypoints(
					{	PathNode::translation(-1_m, 0_m).waypoint, PathNode::pose(0_m, 0_m, {}).waypoint},
					0.4_m, tolerance));
	CHECK(path->root().endTolerance == EndTolerance {});
	CHECK(path->branches().front().transition.distance == 0.4_m);
	CHECK(path->flipPath().nodes().back().endTolerance == tolerance);
	auto copy = path->withEndTolerance( {});
	CHECK(copy.nodes().back().endTolerance == EndTolerance {});
	CHECK(path->nodes().back().endTolerance == tolerance);
	const wpi::math::Pose2d start {-1_m, 0_m, {}};
	PathFollower follower(path, start, {}, [](auto&) {return false;}, [](auto&) {});
	follower.calculate(start, {});
	follower.calculate( {0.011_m, 0_m, {}}, {});
	CHECK_FALSE(follower.isFinished());
	follower.calculate( {0_m, 0_m, wpi::math::Rotation2d {1.1_deg}}, {});
	CHECK_FALSE(follower.isFinished());
	follower.calculate( {0.01_m, 0_m, wpi::math::Rotation2d {1_deg}}, {});
	CHECK(follower.isFinished());
}

TEST_CASE("Fluent chains preserve fork order, handoffs and shared destinations") {
	auto start = PathNode::translation(0_m, 0_m);
	auto fork = PathNode::translation(1_m, 0_m).withEventOnTarget("enter");
	auto turn = PathNode::pointTowards(2_m, 1_m, {}).withMaxVelocity(1.5_mps);
	auto end = PathNode::pose(0_m, 0_m, {}).withEndTolerance(0.04_m, 3_deg);
	auto left = PathBranch::from(fork).to(turn).withCondition("left").withEventAt(0.5, "half").withWaypoint(end);
	auto builder = PathPlannerPath::startAt(start).withWaypoint(fork, 0.6_m).withBranch(left)
	.withBranch(PathBranch::from(fork).to(end));
	left.withEventAt(0.8, "afterSnapshot");
	auto path = builder.build();
	REQUIRE(path->nodes().size() == 4);
	CHECK(path->node(fork.id).waypoint.events == std::vector<std::string> {"enter"});
	CHECK(path->node(turn.id).waypoint.constraints.getMaxVelocity() == 1.5_mps);
	CHECK(path->node(end.id).endTolerance.distance == 0.04_m);
	const auto& edges = path->branches();
	CHECK(edges.at(path->outgoing(start.id).at(0)).transition.distance == 0.25_m);
	const auto& exits = path->outgoing(fork.id);
	REQUIRE(exits.size() == 2);
	const auto& first = edges.at(exits[0]);
	CHECK(first.transition.condition == "left");
	REQUIRE(first.events.size() == 1);
	CHECK(first.events.front().name == "half");
	CHECK(first.events.front().position == 0.5);
	CHECK(edges.at(exits[1]).transition.distance == 0.6_m);
	CHECK(edges.at(exits[1]).targetId == end.id);
	const auto& merged = edges.at(path->outgoing(turn.id).at(0));
	CHECK(merged.targetId == end.id);
	CHECK(merged.events.empty());
	CHECK_THROWS_AS(builder.withBranch(PathBranch::from(end).to(start)).build(), std::invalid_argument);
}

TEST_CASE("Follower uses configured PID gains and period for all three corrections") {
	auto node = PathNode::pointTowards(1_m, 0_m, {1_m, 1_m}, {}, true);
	auto path = PathPlannerPath::startAt(node).build();
	PathFollowerGains gains {.translation = {0,1,0}, .crossTrack = {0,0,.01}, .rotation = {0,1,0}};
	PathFollower follower(path, {}, {}, [](auto&) {return false;}, [](auto&) {}, 10_ms, {}, gains);
	auto first = follower.calculate( {}, {});
	CHECK(first.vx.value() == Catch::Approx(.01));
	CHECK(first.omega.value() == Catch::Approx(.01 * std::numbers::pi / 4));
	// Directly above the target, forward motion points down and cross-track correction points left.
	auto offset = follower.calculate( {1_m, .2_m, {}}, {});
	CHECK(offset.vx.value() == Catch::Approx(-.2));
	CHECK(offset.vy.value() == Catch::Approx(-.012));
	CHECK(follower.calculate( {1_m, .2_m, {}}, {}).vx.value() == Catch::Approx(0).margin(1e-9));
}

TEST_CASE("Speed uses the shortest reachable polyline after each handoff") {
	auto path = std::make_shared<PathPlannerPath>(PathPlannerPath::fromFile(fixtures / "paths/DistanceToEnd.path"));
	wpi::math::Pose2d start {-0.05_m, 0_m, {}};
	PathFollower follow(path, start, {}, [](auto&) {return false;}, [](auto&) {});
	CHECK(follow.calculate(start, {}).vx.value() == Catch::Approx(4 * (0.05 + 0.1 + 0.1)));
	follow.calculate( {0_m, 0_m, {}}, {});
	CHECK(follow.calculate( {0.15_m, 0_m, {}}, {}).vx.value() == Catch::Approx(4 * (0.15 + 0.4)));
	follow.calculate( {0.3_m, 0_m, {}}, {});
	CHECK(follow.calculate( {0.3_m, 0.35_m, {}}, {}).vy.value() == Catch::Approx(4 * 0.05));
}

TEST_CASE("Braking limits the combined translation demand and allows small corrections") {
	auto path = PathPlannerPath::startAt(PathNode::translation(3_m, 0_m)).build();
	wpi::math::ChassisVelocities speeds {3_mps, 4_mps, 0_rad_per_s};
	PathFollower follower(path, {}, speeds, [](auto&) {return false;}, [](auto&) {},
			50_ms, {}, {}, 2_mps_sq);

	// At 5 m/s one tick uses 0.25 m of the remaining 1.25 m. The cap is 2 m/s.
	auto demand = follower.calculate( {2_m, 0.75_m, {}}, speeds);
	CHECK(std::hypot(demand.vx.value(), demand.vy.value()) == Catch::Approx(2));
	CHECK(demand.vy.value() == Catch::Approx(-2 * demand.vx.value()));
	CHECK(follower.calculate( {2.7_m, 0_m, {}}, speeds).vx.value() == Catch::Approx(1));
	CHECK(follower.calculate( {2.8_m, 0_m, {}}, speeds).vx.value() == Catch::Approx(0.8));
}

TEST_CASE("GUI fixtures resolve branches in file order and emit only traversed events") {
	auto path = std::make_shared<PathPlannerPath>(PathPlannerPath::fromFile(fixtures / "paths/Branching.path"));
	std::vector<std::string> events;
	wpi::math::Pose2d start {-2_m, 0_m, wpi::math::Rotation2d {}};
	auto emit = [&](const std::string& name) {events.push_back(name);};
	PathFollower follow(path, start, {}, [](auto&) {return false;}, emit);
	follow.calculate(start, {});
	follow.calculate( {-1_m, 0_m, {}}, {});
	follow.calculate( {-1_m, 0_m, {}}, {});
	follow.calculate( {0_m, 0_m, {}}, {});
	CHECK_FALSE(follow.isFinished());
	follow.calculate( {0_m, 0_m, wpi::math::Rotation2d(90_deg)}, {});
	CHECK(follow.isFinished());
	CHECK(events == std::vector<std::string> {"rootTarget","finishTarget","midpoint","atFinish"});
	events.clear();
	PathFollower alternate(path, start, {}, [](auto&) {return true;}, emit);
	auto speeds = alternate.calculate(start, {});
	CHECK(speeds.vx.value() == Catch::Approx(5.0 / std::sqrt(5.0)));
	CHECK(speeds.vy.value() == Catch::Approx(2.5 / std::sqrt(5.0)));
	CHECK(speeds.omega.value() == Catch::Approx(2 * std::numbers::pi * 0.02));
	CHECK(alternate.target().id == "pickup");
	CHECK(events == std::vector<std::string> {"rootTarget","pickupTarget"});
	auto graph = AutoGraph::fromFile(fixtures / "autos/Branching.auto");
	REQUIRE(graph.startingPose());
	CHECK(graph.select(graph.root(), true, [](auto&) {return true;})->id == "abortEdge");
	CHECK(graph.select(graph.root(), true, [](auto&) {return false;})->id == "complete");
	CHECK(graph.select(graph.root(), false, [](auto&) {return false;}) == nullptr);
}

TEST_CASE("Grid pathfinding supplies a graph for two points in one centered grid cell") {
	GridPathfinder planner;
	wpi::math::Translation2d start {-1.0_m, 0_m}, goal {-0.99_m, 0_m};
	planner.setStartPosition(start);
	planner.setGoalPosition(goal);

	REQUIRE(planner.isNewPathAvailable());
	const PathConstraints limits {2_mps, 180_deg_per_s, 360_deg_per_s_sq};
	auto path = planner.getCurrentPath(limits, {});
	REQUIRE(path);
	CHECK(path->root().waypoint.position == start);
	CHECK(path->nodes().back().waypoint.position == goal);
	planner.setGoalPosition( {100_m, 100_m});
	REQUIRE(planner.isNewPathAvailable());
	CHECK_FALSE(planner.getCurrentPath(limits, {}));
	planner.setGoalPosition(goal);
	planner.setDynamicObstacles( { { {-20_m, -20_m}, {20_m, 20_m}}}, start);
	REQUIRE(planner.isNewPathAvailable());
	CHECK_FALSE(planner.getCurrentPath(limits, {}));
	planner.setDynamicObstacles( {}, start);
	REQUIRE(planner.isNewPathAvailable());
	CHECK(planner.getCurrentPath(limits, {}));
}

TEST_CASE("Grid pathfinding smoothing keeps the cells on each side of a diagonal clear") {
	GridPathfinder planner;
	wpi::math::Translation2d start {-0.2_m, -0.2_m}, goal {0.2_m, 0.2_m}, blocked {0_m, -0.2_m};
	planner.setStartPosition(start);
	planner.setGoalPosition(goal);
	planner.setDynamicObstacles( { {blocked, blocked}}, start);
	REQUIRE(planner.isNewPathAvailable());
	auto path = planner.getCurrentPath( {2_mps, 180_deg_per_s, 360_deg_per_s_sq}, {});
	REQUIRE(path);
	REQUIRE(path->nodes().size() >= 3);
	auto corner = path->nodes().at(1).waypoint.position;
	CHECK(corner.Y() > corner.X());
}

TEST_CASE("The heading profile advances by the supplied loop period") {
	Waypoint goal;
	goal.type = WaypointType::Pose;
	goal.rotation = wpi::math::Rotation2d(90_deg);
	goal.constraints = {3_mps, 540_deg_per_s, 1_rad_per_s_sq};
	auto path = std::make_shared<PathPlannerPath>(PathPlannerPath::fromWaypoints( {goal}));
	for (auto period : {10_ms, 20_ms}) {
		PathFollower follower(path, {}, {}, [](auto&) {return false;}, [](auto&) {}, period);
		double seconds = wpi::units::second_t(period).value();
		CHECK(follower.calculate( {}, {}).omega.value() == Catch::Approx(5.0 * 0.5 * seconds * seconds));
	}
}
