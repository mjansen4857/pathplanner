#include "pathplanner/lib/util/PPLibTelemetry.h"
#include <atomic>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/DoubleArrayTopic.hpp>
#include <wpi/nt/StructTopic.hpp>
#include <wpi/nt/StructArrayTopic.hpp>

using namespace pathplanner;

namespace {
std::atomic_bool competitionMode { false };
struct Telemetry {
	wpi::nt::NetworkTableInstance nt =
			wpi::nt::NetworkTableInstance::GetDefault();
	wpi::nt::DoubleArrayPublisher velocities = nt.GetDoubleArrayTopic(
			"/PathPlanner/vel").Publish();
	wpi::nt::StructPublisher<wpi::math::Pose2d> pose = nt.GetStructTopic
			< wpi::math::Pose2d > ("/PathPlanner/currentPose").Publish();
	wpi::nt::StructPublisher<wpi::math::Pose2d> target = nt.GetStructTopic
			< wpi::math::Pose2d > ("/PathPlanner/targetPose").Publish();
	wpi::nt::StructArrayPublisher<wpi::math::Pose2d> segment =
			nt.GetStructArrayTopic < wpi::math::Pose2d
					> ("/PathPlanner/activePath").Publish();
};
Telemetry& telemetry() {
	static Telemetry publishers;
	return publishers;
}
}

void PPLibTelemetry::enableCompetitionMode() {
	competitionMode = true;
}

void PPLibTelemetry::update(const wpi::math::Pose2d &robot,
		const wpi::math::Pose2d &target,
		std::span<const wpi::math::Pose2d> segment,
		const wpi::math::ChassisVelocities &measured,
		const wpi::math::ChassisVelocities &commanded) {
	if (competitionMode)
		return;
	auto &nt = telemetry();
	nt.pose.Set(robot);
	nt.target.Set(target);
	nt.segment.Set(segment);
	std::array velocities { std::hypot(measured.vx.value(),
			measured.vy.value()), std::hypot(commanded.vx.value(),
			commanded.vy.value()), measured.omega.value(),
			commanded.omega.value() };
	nt.velocities.Set(velocities);
}

void PPLibTelemetry::clearPath() {
	if (!competitionMode)
		telemetry().segment.Set( { });
}
