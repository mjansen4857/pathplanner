#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <wpi/units/length.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/torque.hpp>
#include <wpi/units/current.hpp>
#include <wpi/math/system/DCMotor.hpp>

namespace pathplanner {
class ModuleConfig {
public:
	wpi::units::meter_t wheelRadius;
	wpi::units::meters_per_second_t maxDriveVelocityMPS;
	double wheelCOF = 0.0;
	wpi::math::DCMotor driveMotor;
	wpi::units::ampere_t driveCurrentLimit;

	wpi::units::radians_per_second_t maxDriveVelocityRadPerSec;

	wpi::units::newton_meter_t torqueLoss;

	ModuleConfig() : driveMotor(wpi::math::DCMotor::CIM()) {
	}

	/** A single swerve module with a geared drive motor. */
	ModuleConfig(wpi::units::meter_t radius, double cof,
			wpi::math::DCMotor motor, wpi::units::ampere_t currentLimit,
			wpi::units::ampere_t frictionCurrent) : wheelRadius(radius), wheelCOF(
			cof), driveMotor(motor), driveCurrentLimit(currentLimit) {
		if (!(radius > 0_m && cof > 0 && currentLimit > 0_A
				&& frictionCurrent >= 0_A)
				|| !std::isfinite(
						radius.value() + cof + currentLimit.value()
								+ frictionCurrent.value())) {
			throw std::invalid_argument("Invalid swerve module configuration");
		}
		torqueLoss = motor.Torque(frictionCurrent);
		maxDriveVelocityRadPerSec = std::max(0_rad_per_s,
				motor.Velocity(torqueLoss, 12_V));
		maxDriveVelocityMPS = wpi::units::meters_per_second_t {
				maxDriveVelocityRadPerSec.value() * radius.value() };
	}
};
}
