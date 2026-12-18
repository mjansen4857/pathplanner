#include "pathplanner/lib/commands/PathPlannerAuto.h"
#include "pathplanner/lib/auto/PathPlannerCommands.h"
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

TEST_CASE("Waypoint triggers hold through drive ticks and release on handoff, completion and interruption") {
	wpi::math::Pose2d pose;
	RobotConfig config {50_kg, wpi::units::kilogram_square_meter_t {6},
		{	0.05_m, 1.2, wpi::math::DCMotor::KrakenX60().WithReduction(6.75), 500_A, 0_A},
		{	{	0.3_m, 0.3_m}, {0.3_m, -0.3_m}, {-0.3_m, 0.3_m}, {-0.3_m, -0.3_m}}};
	SwerveDriveConfig drive {.config = config, .pose = [&] {return pose;},
		.resetPose = [&](auto next) {pose = next;}, .speeds = [] {return wpi::math::ChassisVelocities {};},
		.modules = [&] {return config.toSwerveModuleVelocities( {});},
		.output = [](const auto&) {}, .shouldFlip = [] {return false;}};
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
