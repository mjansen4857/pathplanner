#pragma once

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/velocity.hpp>

namespace pathplanner {
/** Motion limits for pathfinding or an individual waypoint. */
class PathConstraints {
public:
	constexpr PathConstraints(wpi::units::meters_per_second_t maxVel,
			wpi::units::radians_per_second_t maxAngularVel,
			wpi::units::radians_per_second_squared_t maxAngularAccel) :
			m_maxVelocity(maxVel), m_maxAngularVelocity(maxAngularVel),
			m_maxAngularAcceleration(maxAngularAccel) {
		if (!valid(maxVel.value()) || !valid(maxAngularVel.value())
				|| !valid(maxAngularAccel.value()))
			throw std::invalid_argument(
					"Path constraints must be finite and nonnegative");
	}

	constexpr wpi::units::meters_per_second_t getMaxVelocity() const {
		return m_maxVelocity;
	}

	constexpr wpi::units::radians_per_second_t getMaxAngularVelocity() const {
		return m_maxAngularVelocity;
	}

	constexpr wpi::units::radians_per_second_squared_t getMaxAngularAcceleration() const {
		return m_maxAngularAcceleration;
	}

	/** Apply a pathfinding cap without relaxing any tighter waypoint limit. */
	constexpr PathConstraints min(const PathConstraints &cap) const {
		return { std::min(m_maxVelocity, cap.m_maxVelocity),
				std::min(m_maxAngularVelocity, cap.m_maxAngularVelocity),
				std::min(m_maxAngularAcceleration, cap.m_maxAngularAcceleration) };
	}

	bool operator==(const PathConstraints&) const = default;

private:
	static constexpr bool valid(double value) {
		return value >= 0 && value <= std::numeric_limits<double>::max();
	}

	wpi::units::meters_per_second_t m_maxVelocity;
	wpi::units::radians_per_second_t m_maxAngularVelocity;
	wpi::units::radians_per_second_squared_t m_maxAngularAcceleration;
};
}
