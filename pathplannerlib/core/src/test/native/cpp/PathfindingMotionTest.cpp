#include "pathplanner/lib/controllers/SwerveMotion.h"
#include "pathplanner/lib/pathfinding/GridPathfinder.h"
#include "pathplanner/lib/pathfinding/Pathfinding.h"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <wpi/hal/HAL.h>

using namespace pathplanner;

namespace {
struct MotionFixture {
	wpi::math::Pose2d pose;
	wpi::math::ChassisVelocities output;
	std::vector<std::string> events;
	const PathConstraints limits { 2_mps, 180_deg_per_s,
			360_deg_per_s_sq };

	MotionFixture() {
		static const auto initialized = HAL_Initialize();
		REQUIRE(initialized);
		const auto grid =
				std::filesystem::path(__FILE__).parent_path().parent_path().parent_path()
						/ "resources/pathplanner/pathfinding/fine-grid.json";
		Pathfinding::setPathfinder(std::make_unique < GridPathfinder > (grid));
	}

	~MotionFixture() {
		Pathfinding::setPathfinder(nullptr);
	}

	SwerveMotion makeMotion() {
		RobotConfig config { 50_kg, wpi::units::kilogram_square_meter_t { 6 }, {
				0.05_m, 1.2, wpi::math::DCMotor::KrakenX60().WithReduction(
						6.75), 500_A, 0_A }, { { 0.3_m, 0.3_m },
				{ 0.3_m, -0.3_m }, { -0.3_m, 0.3_m }, { -0.3_m, -0.3_m } } };
		SwerveDriveConfig
		drive { .config = config, .pose = [this] {
			return pose;
		}, .resetPose = [this](auto next) {
			pose = next;
		}, .speeds = [] {
			return wpi::math::ChassisVelocities { };
		}, .modules = [config] {
			return config.toSwerveModuleVelocities( { });
		}, .output = [this](const auto &point) {
			output = point.robotRelativeSpeeds;
		}, .shouldFlip = [] {
			return false;
		} };
		return {drive, [](const auto &) {return false;},
			[this](const auto &name) {events.push_back(name);}};
	}
};
}

TEST_CASE_METHOD(MotionFixture, "Pathfinding limits apply only until the authored path starts") {
	const wpi::math::Pose2d goal {0.2_m, 0_m, {}};
	auto path = PathPlannerPath::startAt(PathNode::translation(goal.X(), goal.Y()))
			.withWaypoint(PathNode::translation(1_m, 0_m).withMaxVelocity(0.15_mps)).build();
	const PathConstraints cap {0.05_mps, 2_rad_per_s, 3_rad_per_s_sq};
	auto motion = makeMotion();
	motion.pathfind(goal, cap, path);
	motion.tick();
	CHECK(output.vx.value() == Catch::Approx(0.05));
	pose = goal;
	motion.tick();
	motion.tick();
	CHECK(output.vx.value() == Catch::Approx(0.15));
}

TEST_CASE_METHOD(MotionFixture, "Pathfinding caps a custom planner that returns higher limits") {
	struct FasterPlanner : GridPathfinder {
		std::shared_ptr<const PathPlannerPath> getPathUpdate(
				const wpi::math::Translation2d &position,
				std::shared_ptr<const PathPlannerPath> active, const PathNode *target,
				PathConstraints, wpi::math::Rotation2d heading,
				std::optional<EndTolerance> tolerance) override {
			return GridPathfinder::getPathUpdate(position, active, target,
					{1_mps, 3_rad_per_s, 4_rad_per_s_sq}, heading, tolerance);
		}
	};
	Pathfinding::setPathfinder(std::make_unique<FasterPlanner>());
	auto motion = makeMotion();
	motion.pathfind({1_m, 0_m, {}}, {0.05_mps, 2_rad_per_s, 3_rad_per_s_sq});
	motion.tick();
	CHECK(output.vx.value() == Catch::Approx(0.05));
}

TEST_CASE_METHOD(MotionFixture, "Manual paths limit angular acceleration while translating") {
	auto target = PathNode::pointTowards(2_m, 0_m, {0_m, 2_m}, {}, true)
			.withConstraints({0.05_mps, 2_rad_per_s, 0.1_rad_per_s_sq});
	auto motion = makeMotion();
	motion.follow(PathPlannerPath::startAt(target).build());
	double previousOmega = 0;
	for (int i = 0; i < 5; ++i) {
		motion.tick();
		CHECK(output.omega.value() - previousOmega <= 0.1 * 0.02 + 1e-9);
		CHECK(std::hypot(output.vx.value(), output.vy.value()) <= 0.05 + 1e-9);
		previousOmega = output.omega.value();
	}
	CHECK(output.omega > 0_rad_per_s);
	CHECK(output.vx > 0_mps);
}

TEST_CASE_METHOD(MotionFixture, "Zero angular acceleration still allows translation") {
	auto path = PathPlannerPath::startAt(PathNode::pose(1_m, 1_m,
			wpi::math::Rotation2d {90_deg}).withConstraints(
					{1_mps, 3_rad_per_s, 0_rad_per_s_sq})).build();
	auto motion = makeMotion();
	motion.follow(path);
	motion.tick();
	CHECK(output.vx > 0_mps);
	CHECK(output.vy > 0_mps);
	CHECK(output.omega.value() == Catch::Approx(0).margin(1e-9));
}

TEST_CASE_METHOD(MotionFixture, "A tight tolerance drives a one-centimeter move within one cell") {
	auto motion = makeMotion();
	motion.pathfind( {0.01_m, 0_m, {}}, limits, nullptr, EndTolerance {0.002_m, 2_deg});
	motion.tick();
	CHECK_FALSE(motion.isFinished());
	CHECK(output.vx > 0_mps);
	CHECK(output.vy.value() == Catch::Approx(0).margin(1e-9));
	pose = {0.009_m, 0_m, {}};
	motion.tick();
	CHECK(motion.isFinished());
}

TEST_CASE_METHOD(MotionFixture, "A pure heading change turns without translating") {
	auto motion = makeMotion();
	motion.pathfind( {0_m, 0_m, wpi::math::Rotation2d {90_deg}}, limits);
	for (int i = 0; i < 3; ++i)
	motion.tick();
	CHECK_FALSE(motion.isFinished());
	CHECK(output.omega > 0_rad_per_s);
	CHECK(output.vx.value() == Catch::Approx(0).margin(1e-9));
	CHECK(output.vy.value() == Catch::Approx(0).margin(1e-9));
	pose = {0_m, 0_m, wpi::math::Rotation2d {89_deg}};
	motion.tick();
	CHECK(motion.isFinished());
}

TEST_CASE_METHOD(MotionFixture, "Losing the only route stops a moving robot and allows a new command") {
	pose = {-0.3_m, 0_m, {}};
	const wpi::math::Pose2d goal {0.3_m, 0_m, {}};
	auto motion = makeMotion();
	motion.pathfind(goal, limits);
	motion.tick();
	REQUIRE(output.vx > 0_mps);
	Pathfinding::setDynamicObstacles( { { {0_m, -0.2_m}, {0_m, 0.2_m}}}, pose.Translation());
	motion.tick();
	CHECK(motion.isFinished());
	CHECK(output.vx == 0_mps);
	CHECK(output.vy == 0_mps);
	CHECK(output.omega == 0_rad_per_s);
	Pathfinding::setDynamicObstacles( {}, pose.Translation());
	motion.tick();
	CHECK(motion.isFinished());
	auto retry = makeMotion();
	retry.pathfind(goal, limits);
	retry.tick();
	CHECK_FALSE(retry.isFinished());
	CHECK(output.vx > 0_mps);
	pose = goal;
	retry.tick();
	CHECK(retry.isFinished());
}

TEST_CASE_METHOD(MotionFixture, "Canceled request cannot consume a later goal") {
	pose = {-0.3_m, 0_m, {}};
	auto old = makeMotion();
	old.pathfind( {0.3_m, 0_m, {}}, limits);
	Pathfinding::setDynamicObstacles( { { {0_m, -0.2_m}, {0_m, 0.2_m}}}, pose.Translation());
	old.stop();
	auto next = makeMotion();
	next.pathfind( {-0.1_m, 0_m, {}}, limits);
	old.tick();
	CHECK(old.isFinished());
	CHECK(Pathfinding::isNewPathAvailable());
	next.tick();
	CHECK_FALSE(Pathfinding::isNewPathAvailable());
	CHECK(output.vx > 0_mps);
	pose = {-0.1_m, 0_m, {}};
	next.tick();
	CHECK(next.isFinished());
}

TEST_CASE_METHOD(MotionFixture, "Reaching the free approach target hands off to a blocked authored root") {
	pose = {-0.2_m, 0_m, {}};
	const wpi::math::Pose2d goal {0.18_m, 0_m, {}};
	auto path = PathPlannerPath::startAt(PathNode::translation(goal.X(), goal.Y())
			.withEndTolerance(0.01_m, 2_deg).withEventOnTarget("root")).build();
	Pathfinding::setDynamicObstacles( { {goal.Translation(), goal.Translation()}}, pose.Translation());
	auto motion = makeMotion();
	motion.pathfind(goal, limits, path, EndTolerance {0.01_m, 2_deg});
	motion.tick();
	CHECK(events.empty());
	pose = {0.1_m, 0_m, {}};
	motion.tick();
	CHECK(events == std::vector<std::string> {"root"});
	motion.tick();
	CHECK_FALSE(motion.isFinished());
	CHECK(output.vx > 0_mps);
	pose = goal;
	motion.tick();
	CHECK(motion.isFinished());
}

TEST_CASE_METHOD(MotionFixture, "The first free waypoint cannot be skipped inside a blocked cell") {
	pose = {0.04_m, 0_m, {}};
	Pathfinding::setDynamicObstacles( { { {0_m, 0_m}, {0_m, 0_m}}}, pose.Translation());
	auto motion = makeMotion();
	// The nearest free center is also the goal, already within the default 10 cm tolerance.
	motion.pathfind( {0.1_m, 0_m, {}}, limits);
	motion.tick();
	CHECK_FALSE(motion.isFinished());
	CHECK(output.vx > 0_mps);
	pose = {0.1_m, 0_m, {}};
	motion.tick();
	CHECK(motion.isFinished());
}
