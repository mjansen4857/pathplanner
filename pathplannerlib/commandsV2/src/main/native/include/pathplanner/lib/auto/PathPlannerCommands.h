#pragma once
#include "pathplanner/lib/auto/AutoBindings.h"
#include "pathplanner/lib/config/SwerveDriveConfig.h"
#include "pathplanner/lib/path/PathPlannerPath.h"
#include <wpi/tunables/Selectable.hpp>

namespace pathplanner {
class PathPlannerCommands {
public:
	PathPlannerCommands(SwerveDriveConfig drive, AutoBindings bindings,
			wpi::cmd::Requirements driveRequirements) : m_drive(
			std::move(drive)), m_bindings(std::move(bindings)), m_requirements(
			driveRequirements) {
	}
	static PathPlannerCommands configure(SwerveDriveConfig drive,
			AutoBindings bindings, wpi::cmd::Requirements requirements) {
		return {std::move(drive), std::move(bindings), requirements};
	}
	PathPlannerCommands withBindings(AutoBindings bindings) const {
		return {m_drive, std::move(bindings), m_requirements};
	}
	wpi::cmd::CommandPtr followPath(
			std::shared_ptr<const PathPlannerPath> path) const;
	wpi::cmd::CommandPtr pathfindToPose(wpi::math::Pose2d goal,
			PathConstraints constraints) const;
	wpi::cmd::CommandPtr pathfindThenFollowPath(
			std::shared_ptr<const PathPlannerPath> path,
			PathConstraints constraints) const;
	wpi::cmd::CommandPtr buildAuto(const std::string &name, bool resetOdometry =
			false) const;
	static std::vector<std::string> getAllAutoNames();
	wpi::tunables::Selectable<std::shared_ptr<wpi::cmd::Command>> buildAutoChooser(
			const std::string &defaultAuto = "",
			bool resetOdometry = false) const;
private:
	SwerveDriveConfig m_drive;
	AutoBindings m_bindings;
	wpi::cmd::Requirements m_requirements;
};
}
