#pragma once
#include "pathplanner/lib/commands/FollowPathCommand.h"
#include "pathplanner/lib/graph/AutoGraph.h"
#include "pathplanner/lib/auto/NamedCommands.h"

namespace pathplanner {
class PathPlannerAuto: public wpi::cmd::CommandHelper<wpi::cmd::Command,
		PathPlannerAuto> {
public:
	using PathLoader = std::function<std::shared_ptr<const PathPlannerPath>(const std::string&)>;
	PathPlannerAuto(AutoGraph graph, SwerveDriveConfig drive,
			NamedCommands bindings, wpi::cmd::Requirements driveRequirements,
			bool resetOdometry = false, PathLoader load =
					PathPlannerPath::fromPathFile);
	void Initialize() override;
	void Execute() override;
	bool IsFinished() override {
		return m_finished;
	}
	void End(bool interrupted) override;
private:
	void enter(const AutoNode &node);
	void advance();
	AutoGraph m_graph;
	SwerveDriveConfig m_drive;
	NamedCommands m_bindings;
	bool m_resetOdometry, m_flipped = false, m_finished = false;
	std::map<std::string, std::shared_ptr<const PathPlannerPath>> m_paths;
	const AutoNode *m_node = nullptr;
	std::unique_ptr<wpi::cmd::Command> m_child;
};
}
