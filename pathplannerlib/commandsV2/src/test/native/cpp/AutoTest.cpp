#include "pathplanner/lib/commands/PathPlannerAuto.h"
#include "pathplanner/lib/auto/PathPlannerCommands.h"
#include "pathplanner/lib/pathfinding/Pathfinding.h"
#include <catch2/catch_test_macros.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/simulation/DriverStationSim.hpp>

using namespace pathplanner;

TEST_CASE("Named events and external commands have separate bindings and lifecycles") {
	auto& scheduler = wpi::cmd::CommandScheduler::GetInstance();
	wpi::sim::DriverStationSim::SetEnabled(true);
	wpi::sim::DriverStationSim::NotifyNewData();
	int starts = 0, interrupts = 0, finishes = 0, pulses = 0;
	bool leave = false;
	AutoBindings names;
	names.registerCondition("leave", [&] {return leave;});
	names.registerCommand("work", [&] {
				return wpi::cmd::StartEnd([&] {++starts;}, [&] {++interrupts;});
			});
	names.registerCommand("next", [&] {return wpi::cmd::RunOnce([&] {++finishes;});});
	names.event("work").OnTrue(wpi::cmd::RunOnce([&] {++pulses;}));
	AutoGraph graph( { {"a", AutoNodeType::External, "work", {"work"}}, {"b", AutoNodeType::External, "next", {}}},
			{	{	"edge", "a", "b", Transition::when("leave"), {}}});
	SwerveDriveConfig drive {};
	drive.shouldFlip = [] {return false;};
	auto command = PathPlannerAuto(graph, drive, names, {}).ToPtr();
	scheduler.Schedule(command);
	scheduler.Run();
	CHECK(starts == 1);
	CHECK(pulses == 1);
	CHECK(interrupts == 0);
	leave = true;
	scheduler.Run();
	scheduler.Run();
	CHECK(interrupts == 1);
	CHECK(finishes == 1);
	CHECK_FALSE(command.IsScheduled());
}

TEST_CASE("An initial event may interrupt the auto and end the initialized child") {
	auto& scheduler = wpi::cmd::CommandScheduler::GetInstance();
	wpi::sim::DriverStationSim::SetEnabled(true);
	wpi::sim::DriverStationSim::NotifyNewData();
	struct Drive : wpi::cmd::SubsystemBase {}drive;
	int starts = 0, ends = 0, takeovers = 0;
	AutoBindings bindings;
	bindings.registerCommand("work", [&] {
				return wpi::cmd::StartEnd([&] {++starts;}, [&] {++ends;}, {&drive});
			}, {&drive});
	bindings.event("takeover").OnTrue(wpi::cmd::RunOnce([&] {++takeovers;}, {&drive}));
	AutoGraph graph( { {"a", AutoNodeType::External, "work", {"takeover"}}}, {});
	SwerveDriveConfig io {};
	io.shouldFlip = [] {return false;};
	auto command = PathPlannerAuto(graph, io, bindings, {}).ToPtr();
	scheduler.Schedule(command);
	scheduler.Run();
	CHECK_FALSE(command.IsScheduled());
	CHECK(starts == 1);
	CHECK(ends == 1);
	CHECK(takeovers == 1);
}

namespace {
SwerveDriveConfig makeDrive(wpi::math::Pose2d &pose) {
	RobotConfig config { 50_kg, wpi::units::kilogram_square_meter_t { 6 }, {
			0.05_m, 1.2, wpi::math::DCMotor::KrakenX60().WithReduction(6.75),
			500_A, 0_A }, { { 0.3_m, 0.3_m }, { 0.3_m, -0.3_m },
			{ -0.3_m, 0.3_m }, { -0.3_m, -0.3_m } } };
	SwerveDriveConfig
	drive { .config = config, .pose = [&pose] {
		return pose;
	}, .resetPose = [&pose](auto next) {
		pose = next;
	}, .speeds = [] {
		return wpi::math::ChassisVelocities { };
	}, .modules = [config] {
		return config.toSwerveModuleVelocities( { });
	}, .output = [](const auto&) {
	}, .shouldFlip = [] {
		return false;
	} };
	return drive;
}
}

TEST_CASE("Pathfinding honors the selected tolerance and preserves the authored handoff") {
	wpi::math::Pose2d pose;
	AutoBindings bindings;
	PathPlannerCommands commands {makeDrive(pose), bindings, {}};
	const wpi::math::Pose2d target {0.05_m, 0_m, {}};
	const EndTolerance tolerance {0.01_m, 2_deg};
	const PathConstraints limits {1_mps, 90_deg_per_s, 180_deg_per_s_sq};
	auto defaults = commands.pathfindToPose(target, limits);
	defaults.get()->Initialize();
	defaults.get()->Execute();
	CHECK(defaults.get()->IsFinished());
	defaults.get()->End(false);

	auto precise = commands.pathfindToPose(target, limits, tolerance);
	precise.get()->Initialize();
	precise.get()->Execute();
	CHECK_FALSE(precise.get()->IsFinished());
	precise.get()->End(true);

	auto entered = bindings.event("entered");
	auto path = PathPlannerPath::startAt(PathNode::translation(0.05_m, 0_m).withEventOnTarget("entered"))
	.withWaypoint(PathNode::translation(0.5_m, 0_m)).build();
	auto joined = commands.pathfindThenFollowPath(path, limits, tolerance);
	joined.get()->Initialize();
	joined.get()->Execute();
	CHECK_FALSE(entered.Get());
	pose = target;
	joined.get()->Execute();
	CHECK(entered.Get());
	joined.get()->Execute();
	CHECK_FALSE(entered.Get());
	pose = {0.46_m, 0_m, {}};
	joined.get()->Execute();
	CHECK(joined.get()->IsFinished());
	joined.get()->End(false);
	Pathfinding::setPathfinder(nullptr);
}

TEST_CASE("No route ends the command and skips the authored path") {
	wpi::math::Pose2d pose;
	AutoBindings bindings;
	auto entered = bindings.event("entered");
	auto path = PathPlannerPath::startAt(PathNode::translation(1_m, 0_m).withEventOnTarget("entered")).build();
	auto command = PathPlannerCommands {makeDrive(pose), bindings, {}}
			.pathfindThenFollowPath(path, {1_mps, 90_deg_per_s, 180_deg_per_s_sq});
	Pathfinding::ensureInitialized();
	Pathfinding::setDynamicObstacles( { { {-20_m, -20_m}, {20_m, 20_m}}}, {});
	command.get()->Initialize();
	command.get()->Execute();
	CHECK(command.get()->IsFinished());
	CHECK_FALSE(entered.Get());
	command.get()->End(false);
	Pathfinding::setPathfinder(nullptr);
}

TEST_CASE("Waypoint triggers hold through drive ticks and release on handoff, completion and interruption") {
	wpi::math::Pose2d pose;
	auto drive = makeDrive(pose);
	AutoBindings bindings;
	auto first = bindings.event("first");
	auto both = bindings.event("both");
	auto last = bindings.event("last");
	auto path = PathPlannerPath::startAt(PathNode::translation(1_m, 0_m).withEventOnTarget("first").withEventOnTarget("both"))
	.withWaypoint(PathNode::translation(3_m, 0_m).withEventOnTarget("last").withEventOnTarget("both")).build();
	auto command = PathPlannerCommands {drive, bindings, {}}.followPath(path);
	command.get()->Initialize();
	command.get()->Execute();
	CHECK(first.Get());
	CHECK(both.Get());
	CHECK_FALSE(last.Get());
	pose = {1_m, 0_m, {}};
	command.get()->Execute();
	CHECK_FALSE(first.Get());
	CHECK(both.Get());
	CHECK(last.Get());
	pose = {3_m, 0_m, {}};
	command.get()->Execute();
	CHECK(command.get()->IsFinished());
	command.get()->End(false);
	CHECK_FALSE(both.Get());
	CHECK_FALSE(last.Get());
	command.get()->Initialize();
	CHECK(first.Get());
	command.get()->End(true);
	CHECK_FALSE(first.Get());
	CHECK_FALSE(both.Get());
}
