#include <gtest/gtest.h>
#include <cmath>
#include <vector>
#include "pathplanner/lib/config/RobotConfig.h"
#include "pathplanner/lib/util/DriveFeedforwards.h"
#include "pathplanner/lib/util/swerve/SwerveSetpoint.h"
#include "pathplanner/lib/util/swerve/SwerveSetpointGenerator.h"

using namespace pathplanner;
using namespace frc;
using namespace units;

static RobotConfig makeDiffDriveConfig() {
	return RobotConfig { 62_kg, 1_kg_sq_m, ModuleConfig { 0.05_m, 4_mps, 1.0,
			frc::DCMotor::NEO(2), 40_A, 1 }, 0.5_m };
}

static RobotConfig makeSwerveConfig() {
	return RobotConfig { 62_kg, 1_kg_sq_m, ModuleConfig { 0.05_m, 4_mps, 1.0,
			frc::DCMotor::NEO(1), 40_A, 1 }, std::vector<Translation2d> {
			Translation2d(0.3_m, 0.3_m), Translation2d(0.3_m, -0.3_m),
			Translation2d(-0.3_m, 0.3_m), Translation2d(-0.3_m, -0.3_m) } };
}

TEST(RobotConfigTest, DesaturateWheelSpeedsDifferentialDrive) {
	RobotConfig config = makeDiffDriveConfig();

	auto states = config.toSwerveModuleStates(
			ChassisSpeeds(1_mps, 0_mps, 0_rad_per_s));
	ASSERT_EQ(2u, states.size());
	EXPECT_NO_THROW(config.desaturateWheelSpeeds(states, 4_mps));

	auto fastStates = config.toSwerveModuleStates(
			ChassisSpeeds(10_mps, 0_mps, 0_rad_per_s));
	auto limited = config.desaturateWheelSpeeds(fastStates, 4_mps);
	ASSERT_EQ(2u, limited.size());
	EXPECT_NEAR(4.0, std::abs(limited[0].speed.value()), 1e-6);
	EXPECT_NEAR(4.0, std::abs(limited[1].speed.value()), 1e-6);
}

TEST(RobotConfigTest, DesaturateWheelSpeedsHolonomic) {
	RobotConfig config = makeSwerveConfig();

	auto states = config.toSwerveModuleStates(
			ChassisSpeeds(10_mps, 0_mps, 0_rad_per_s));
	ASSERT_EQ(4u, states.size());
	auto limited = config.desaturateWheelSpeeds(states, 4_mps);
	ASSERT_EQ(4u, limited.size());
	for (const auto &state : limited) {
		EXPECT_LE(std::abs(state.speed.value()), 4.0 + 1e-6);
	}
}

TEST(SwerveSetpointGeneratorTest, GenerateSetpointDifferentialDriveNoThrow) {
	RobotConfig config = makeDiffDriveConfig();
	SwerveSetpointGenerator generator(config, 10_tps);

	auto prevStates = config.toSwerveModuleStates(ChassisSpeeds());
	SwerveSetpoint prev(frc::ChassisSpeeds(), prevStates,
			DriveFeedforwards::zeros(2));

	EXPECT_NO_THROW(generator.generateSetpoint(prev,
					ChassisSpeeds(1_mps, 0_mps, 0_rad_per_s), std::nullopt, 0.02_s,
					12_V));
}
