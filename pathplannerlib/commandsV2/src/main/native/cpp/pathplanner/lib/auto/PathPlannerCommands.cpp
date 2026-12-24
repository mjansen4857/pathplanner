#include "pathplanner/lib/auto/PathPlannerCommands.h"
#include "pathplanner/lib/commands/PathPlannerAuto.h"
#include "pathplanner/lib/pathfinding/Pathfinding.h"
#include <wpi/commands2/Commands.hpp>
#include <wpi/system/Filesystem.hpp>

using namespace pathplanner;

namespace {
void validate(const PathPlannerPath &path, const AutoBindings &bindings) {
	for (const auto &edge : path.branches()) {
		if (edge.transition.kind == TransitionKind::Condition
				&& !bindings.hasCondition(edge.transition.condition))
			throw std::invalid_argument(
					"Missing path condition: " + edge.transition.condition);
	}
}
SwerveMotion motion(const SwerveDriveConfig &drive,
		const AutoBindings &bindings) {
	return {drive, [bindings](const std::string& key) {return bindings.condition(key);},
		[bindings](const std::string& key) {bindings.pulse(key);},
		[bindings](const auto& previous, const auto& next) {bindings.changeTarget(previous, next);}};
}
std::shared_ptr<const PathPlannerPath> orient(
		std::shared_ptr<const PathPlannerPath> path, bool flip) {
	return flip ? std::make_shared < PathPlannerPath > (path->flipPath()) : path;
}
}

wpi::cmd::CommandPtr PathPlannerCommands::followPath(
		std::shared_ptr<const PathPlannerPath> path) const {
	validate(*path, m_bindings);
	return FollowPathCommand(
			[drive=m_drive, bindings=m_bindings, path=std::move(path)] {
				auto run = motion(drive, bindings);
				run.follow(orient(path, drive.shouldFlip()));
				return run;
			}, m_bindings, m_requirements).ToPtr();
}
wpi::cmd::CommandPtr PathPlannerCommands::pathfindToPose(wpi::math::Pose2d goal,
		PathConstraints constraints,
		std::optional<EndTolerance> tolerance) const {
	Pathfinding::ensureInitialized();
	return FollowPathCommand(
			[drive=m_drive, bindings=m_bindings, goal, constraints, tolerance] {
				auto run = motion(drive, bindings);
				run.pathfind(goal, constraints, nullptr, tolerance);
				return run;
			}, m_bindings, m_requirements).ToPtr();
}

wpi::cmd::CommandPtr PathPlannerCommands::pathfindThenFollowPath(
		std::shared_ptr<const PathPlannerPath> path,
		PathConstraints constraints,
		std::optional<EndTolerance> tolerance) const {
	Pathfinding::ensureInitialized();
	validate(*path, m_bindings);
	return FollowPathCommand(
			[drive=m_drive, bindings=m_bindings, path=std::move(path),
					constraints, tolerance] {
				auto run = motion(drive, bindings);
				auto target = orient(path, drive.shouldFlip());
				const auto &root = target->root().waypoint;
				auto heading = drive.pose().Rotation();
				if (root.type == WaypointType::Pose)
					heading = root.rotation;
				if (root.type == WaypointType::PointTowards) {
					if (auto direction =
							(root.targetPosition - root.position).Angle())
						heading = *direction + root.rotation;
				}
				run.pathfind( { root.position, heading }, constraints, target,
						tolerance);
				return run;
			}, m_bindings, m_requirements).ToPtr();
}
wpi::cmd::CommandPtr PathPlannerCommands::buildAuto(const std::string &name,
		bool resetOdometry) const {
	auto command = PathPlannerAuto(AutoGraph::fromAutoFile(name), m_drive,
			m_bindings, m_requirements, resetOdometry).ToPtr();
	command.get()->SetName(name);
	return command;
}
std::vector<std::string> PathPlannerCommands::getAllAutoNames() {
	std::vector < std::string > names;
	auto dir = std::filesystem::path(wpi::filesystem::GetDeployDirectory())
			/ "pathplanner/autos";
	if (std::filesystem::is_directory(dir)) {
		for (const auto &file : std::filesystem::directory_iterator(dir))
			if (file.is_regular_file() && file.path().extension() == ".auto")
				names.push_back(file.path().stem().string());
	}
	std::sort(names.begin(), names.end());
	return names;
}
wpi::tunables::Selectable<std::shared_ptr<wpi::cmd::Command>> PathPlannerCommands::buildAutoChooser(
		const std::string &defaultAuto, bool resetOdometry) const {
	wpi::tunables::Selectable < std::shared_ptr < wpi::cmd::Command >> chooser;
	chooser.AddDefault("None", wpi::cmd::None().Unwrap());
	for (const auto &name : getAllAutoNames()) {
		chooser.Add(name, buildAuto(name, resetOdometry).Unwrap());
		if (name == defaultAuto)
			chooser.SetDefault(name);
	}
	return chooser;
}

PathPlannerAuto::PathPlannerAuto(AutoGraph graph, SwerveDriveConfig drive,
		AutoBindings bindings, wpi::cmd::Requirements requirements,
		bool resetOdometry, PathLoader load) : m_graph(std::move(graph)), m_drive(
		std::move(drive)), m_bindings(std::move(bindings)), m_resetOdometry(
		resetOdometry) {
	for (const auto &edge : m_graph.branches()) {
		if (edge.transition.kind == TransitionKind::Condition
				&& !m_bindings.hasCondition(edge.transition.condition))
			throw std::invalid_argument(
					"Missing auto condition: " + edge.transition.condition);
	}
	for (const auto &n : m_graph.nodes()) {
		if (n.type == AutoNodeType::External)
			AddRequirements(m_bindings.requirements(n.name));
		else {
			AddRequirements(requirements);
			if (!m_paths.contains(n.name)) {
				auto path = load(n.name);
				if (!path)
					throw std::invalid_argument("Missing path: " + n.name);
				validate(*path, m_bindings);
				m_paths.emplace(n.name, std::move(path));
			}
		}
	}
	if (m_resetOdometry && m_graph.startingPose())
		AddRequirements(requirements);
}

void PathPlannerAuto::Initialize() {
	m_flipped = m_drive.shouldFlip();
	m_finished = m_graph.nodes().empty();
	if (m_resetOdometry && m_graph.startingPose()) {
		auto pose = *m_graph.startingPose();
		m_drive.resetPose(m_flipped ? FlippingUtil::flipFieldPose(pose) : pose);
	}
	if (!m_finished)
		m_bindings.dispatchAfter([this] {
			enter(m_graph.root());
		});
}

void PathPlannerAuto::enter(const AutoNode &node) {
	m_node = &node;
	for (const auto &event : node.events)
		m_bindings.pulse(event);
	if (node.type == AutoNodeType::External)
		m_child = m_bindings.create(node.name);
	else {
		auto path = orient(m_paths.at(node.name), m_flipped);
		m_child = std::make_unique < FollowPathCommand > ([this, path] {
			auto run = motion(m_drive, m_bindings);
			run.follow(path);
			return run;
		}, m_bindings, wpi::cmd::Requirements { });
	}
	m_child->SetComposed(true);
	m_child->Initialize();
}

void PathPlannerAuto::Execute() {
	m_bindings.dispatchAfter([this] {
		advance();
	});
}
void PathPlannerAuto::advance() {
	if (m_finished)
		return;
	bool done = !m_child;
	if (m_child) {
		m_child->Execute();
		done = m_child->IsFinished();
		if (done) {
			m_child->End(false);
			m_child.reset();
		}
	}
	const auto *edge = m_graph.select(*m_node, done,
			[this](const std::string &name) {
				return m_bindings.condition(name);
			});
	if (edge) {
		if (m_child) {
			m_child->End(true);
			m_child.reset();
		}
		for (const auto &event : edge->events)
			m_bindings.pulse(event);
		enter(m_graph.node(edge->targetId));
	} else if (done && m_graph.outgoing(m_node->id).empty())
		m_finished = true;
}
void PathPlannerAuto::End(bool interrupted) {
	m_bindings.dispatchAfter([&] {
		if (m_child) {
			m_child->End(interrupted);
			m_child.reset();
		}
		m_finished = true;
	});
}
