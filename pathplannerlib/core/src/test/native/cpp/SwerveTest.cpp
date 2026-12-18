#include "pathplanner/lib/util/swerve/SwerveSetpointGenerator.h"
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace pathplanner;

TEST_CASE("Four swerve modules respect steering, friction, and speed limits") {
	const auto driveMotor = wpi::math::DCMotor::KrakenX60().WithReduction(6.75);
	RobotConfig config {50_kg, wpi::units::kilogram_square_meter_t {6}, {0.05_m, 1.2, driveMotor, 500_A, 0_A},
		{	{	0.3_m, 0.3_m}, {0.3_m,-0.3_m}, {-0.3_m,0.3_m}, {-0.3_m,-0.3_m}}};
	CHECK(config.maxBrakingAcceleration().value() == Catch::Approx(1.2 * 9.8));
	auto limited = config;
	limited.moduleConfig.driveCurrentLimit = 5_A;
	auto expectedBraking = 4.0 * driveMotor.Torque(5_A) / (0.05_m * 50_kg);
	CHECK(limited.maxBrakingAcceleration().value() == Catch::Approx(expectedBraking.value()));
	SwerveSetpointGenerator generator(config, 10_tps);
	SwerveSetpoint rest { {}, config.toSwerveModuleVelocities( {}), DriveFeedforwards::zeros(4)};
	auto side = generator.generateSetpoint(rest, {0_mps, 2_mps, 0_rad_per_s}, std::nullopt, 20_ms, 12_V);
	for (const auto& module : side.moduleStates) {
		CHECK(module.angle.Degrees().value() == Catch::Approx(72.0));
		CHECK(module.velocity == 0_mps);
	}
	const wpi::math::ChassisVelocities demand {20_mps, 0_mps, 0_rad_per_s};
	auto next = generator.generateSetpoint(rest, demand, std::nullopt, 20_ms, 12_V);
	CHECK(next.robotRelativeSpeeds.vx.value() == Catch::Approx(1.2 * 9.8 * 0.02));
	for (int i = 0; i < 100; ++i) {
		next = generator.generateSetpoint(next, demand, std::nullopt, 20_ms, 12_V);
	}
	CHECK(next.robotRelativeSpeeds.vx <= config.moduleConfig.maxDriveVelocityMPS + 1e-9_mps);
}
