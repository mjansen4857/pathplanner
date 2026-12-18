#include "pathplanner/lib/config/RobotConfig.h"
#include <wpi/system/Filesystem.hpp>
#include <wpi/util/MemoryBuffer.hpp>
#include <wpi/util/json.hpp>
#include <wpi/system/Errors.hpp>

using namespace pathplanner;

RobotConfig::RobotConfig() : swerveKinematics(
		wpi::math::Translation2d(0_m, 0_m), wpi::math::Translation2d(0_m, 0_m),
		wpi::math::Translation2d(0_m, 0_m), wpi::math::Translation2d(0_m, 0_m)) {
}

RobotConfig::RobotConfig(wpi::units::kilogram_t mass,
		wpi::units::kilogram_square_meter_t MOI, ModuleConfig moduleConfig,
		std::vector<wpi::math::Translation2d> moduleOffsets) : mass(mass), MOI(
		MOI), moduleConfig(moduleConfig), moduleLocations(
		std::move(moduleOffsets)), numModules(4), modulePivotDistance {
		moduleLocations.at(0).Norm(), moduleLocations.at(1).Norm(),
		moduleLocations.at(2).Norm(), moduleLocations.at(3).Norm() }, wheelFrictionForce {
		moduleConfig.wheelCOF * ((mass() / numModules) * 9.8) }, maxTorqueFriction(
		wheelFrictionForce * moduleConfig.wheelRadius), swerveKinematics {
		moduleLocations.at(0), moduleLocations.at(1), moduleLocations.at(2),
		moduleLocations.at(3) } {
	if (moduleLocations.size() != 4 || !(mass.value() > 0 && MOI.value() > 0)
			|| !std::isfinite(mass.value() + MOI.value())) {
		throw std::invalid_argument(
				"Expected a positive mass and moment of inertia and four swerve module offsets");
	}
	for (size_t i = 0; i < numModules; i++) {
		if (!(modulePivotDistance[i] > 0_m)
				|| !std::isfinite(modulePivotDistance[i].value())) {
			throw std::invalid_argument(
					"Module offsets must be finite and nonzero");
		}
		wpi::math::Translation2d modPosReciprocal = wpi::math::Translation2d(
				wpi::units::meter_t { 1.0 / moduleLocations.at(i).Norm()() },
				moduleLocations.at(i).Angle().value_or(
						wpi::math::Rotation2d { }));
		swerveForceKinematics.template block<2, 3>(i * 2, 0) << 1, 0, (-modPosReciprocal.Y()).value(), 0, 1, (modPosReciprocal.X()).value();
	}
}

wpi::units::meters_per_second_squared_t RobotConfig::maxBrakingAcceleration() const {
	const auto &motor = moduleConfig.driveMotor;
	auto current = std::min(moduleConfig.driveCurrentLimit, motor.stallCurrent);
	auto torque = std::min(motor.Torque(current) + moduleConfig.torqueLoss,
			maxTorqueFriction);
	return static_cast<double>(numModules) * torque
			/ (moduleConfig.wheelRadius * mass);
}

RobotConfig RobotConfig::fromGUISettings() {
	const std::string filePath = wpi::filesystem::GetDeployDirectory()
			+ "/pathplanner/settings.json";

	auto fileBuffer = wpi::util::MemoryBuffer::GetFile(filePath);

	if (!fileBuffer) {
		throw WPILIB_MakeError(wpi::err::Error,
				"PathPlanner settings file could not be read");
	}

	auto charBuffer = fileBuffer.value()->GetCharBuffer();
	wpi::util::json json = wpi::util::json::parse_or_throw(std::string_view {
			charBuffer.data(), charBuffer.size() });

	wpi::units::kilogram_t mass { json.at("robotMass").get_number() };
	wpi::units::kilogram_square_meter_t MOI { json.at("robotMOI").get_number() };
	wpi::units::meter_t wheelRadius { json.at("driveWheelRadius").get_number() };
	double gearing = json.at("driveGearing").get_number();
	wpi::units::ampere_t frictionCurrent {
			json.contains("frictionTorqueCurrent") ?
					json.at("frictionTorqueCurrent").get_number() : 0 };
	double wheelCOF = json.at("wheelCOF").get_number();
	std::string driveMotor = json.at("driveMotorType").get_string();
	wpi::units::ampere_t driveCurrentLimit {
			json.at("driveCurrentLimit").get_number() };

	if (!(gearing > 0) || !std::isfinite(gearing))
		throw std::invalid_argument("Expected positive drive gearing");
	constexpr int numMotors = 1;
	wpi::math::DCMotor gearbox = RobotConfig::getMotorFromSettingsString(
			driveMotor, numMotors).WithReduction(gearing);

	ModuleConfig moduleConfig(wheelRadius, wheelCOF, gearbox, driveCurrentLimit,
			frictionCurrent);

	wpi::units::meter_t flModuleX { json.at("flModuleX").get_number() };
	wpi::units::meter_t flModuleY { json.at("flModuleY").get_number() };
	wpi::units::meter_t frModuleX { json.at("frModuleX").get_number() };
	wpi::units::meter_t frModuleY { json.at("frModuleY").get_number() };
	wpi::units::meter_t blModuleX { json.at("blModuleX").get_number() };
	wpi::units::meter_t blModuleY { json.at("blModuleY").get_number() };
	wpi::units::meter_t brModuleX { json.at("brModuleX").get_number() };
	wpi::units::meter_t brModuleY { json.at("brModuleY").get_number() };

	return RobotConfig(mass, MOI, moduleConfig,
			{ wpi::math::Translation2d(flModuleX, flModuleY),
					wpi::math::Translation2d(frModuleX, frModuleY),
					wpi::math::Translation2d(blModuleX, blModuleY),
					wpi::math::Translation2d(brModuleX, brModuleY) });
}

wpi::math::DCMotor RobotConfig::getMotorFromSettingsString(std::string motorStr,
		int numMotors) {
	if (motorStr == "krakenX60") {
		return wpi::math::DCMotor::KrakenX60(numMotors);
	} else if (motorStr == "krakenX60FOC") {
		return wpi::math::DCMotor::KrakenX60FOC(numMotors);
	} else if (motorStr == "falcon500") {
		return wpi::math::DCMotor::Falcon500(numMotors);
	} else if (motorStr == "falcon500FOC") {
		return wpi::math::DCMotor::Falcon500FOC(numMotors);
	} else if (motorStr == "vortex") {
		return wpi::math::DCMotor::NeoVortex(numMotors);
	} else if (motorStr == "NEO") {
		return wpi::math::DCMotor::NEO(numMotors);
	} else if (motorStr == "CIM") {
		return wpi::math::DCMotor::CIM(numMotors);
	} else if (motorStr == "miniCIM") {
		return wpi::math::DCMotor::MiniCIM(numMotors);
	} else {
		throw std::invalid_argument("Unknown motor type string: " + motorStr);
	}
}

std::vector<wpi::math::SwerveModuleVelocity> RobotConfig::toSwerveModuleVelocities(
		wpi::math::ChassisVelocities speeds) const {
	auto states = swerveKinematics.ToWheelVelocities(speeds);
	return {states.begin(), states.end()};
}

wpi::math::ChassisVelocities RobotConfig::toChassisVelocities(
		std::vector<wpi::math::SwerveModuleVelocity> states) const {
	return swerveKinematics.ToChassisVelocities( { states.at(0), states.at(1),
			states.at(2), states.at(3) });
}

std::vector<wpi::math::SwerveModuleVelocity> RobotConfig::desaturateWheelSpeeds(
		std::vector<wpi::math::SwerveModuleVelocity> moduleStates,
		wpi::units::meters_per_second_t maxSpeed) const {
	wpi::util::array < wpi::math::SwerveModuleVelocity, 4 > wpiStates {
			moduleStates.at(0), moduleStates.at(1), moduleStates.at(2),
			moduleStates.at(3) };
	wpiStates = wpi::math::SwerveDriveKinematics < 4
			> ::DesaturateWheelVelocities(wpiStates, maxSpeed);

	return std::vector < wpi::math::SwerveModuleVelocity
			> (wpiStates.begin(), wpiStates.end());
}

std::vector<wpi::math::Translation2d> RobotConfig::chassisForcesToWheelForceVectors(
		wpi::math::ChassisVelocities chassisForces) const {
	Eigen::Vector3d chassisForceVector { chassisForces.vx.value(),
			chassisForces.vy.value(), chassisForces.omega.value() };
	std::vector < wpi::math::Translation2d > forceVectors;

	wpi::math::Matrixd < 4 * 2, 1 > moduleForceMatrix = swerveForceKinematics
			* (chassisForceVector / numModules);
	for (size_t i = 0; i < numModules; i++) {
		wpi::units::meter_t x { moduleForceMatrix(i * 2, 0) };
		wpi::units::meter_t y { moduleForceMatrix(i * 2 + 1, 0) };

		forceVectors.emplace_back(x, y);
	}

	return forceVectors;
}
