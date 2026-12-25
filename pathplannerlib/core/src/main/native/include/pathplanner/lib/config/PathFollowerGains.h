#pragma once
#include <cmath>

namespace pathplanner {
/** Proportional, integral, and derivative gains for one feedback controller. */
struct PIDConstants {
	double kP = 0, kI = 0, kD = 0;

	bool isValid() const {
		return std::isfinite(kP) && std::isfinite(kI) && std::isfinite(kD)
				&& kP >= 0 && kI >= 0 && kD >= 0;
	}
};

/** Feedback for remaining path distance (m), signed cross-track error (m), and heading (rad). */
struct PathFollowerGains {
	PIDConstants translation { 4, 0, 0 };
	PIDConstants crossTrack { 2, 0, 0 };
	/** Used for both profiled and unprofiled rotation. */
	PIDConstants rotation { 5, 0, 0 };
};
}
