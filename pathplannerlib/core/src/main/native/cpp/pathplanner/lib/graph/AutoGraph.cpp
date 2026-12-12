#include "pathplanner/lib/graph/AutoGraph.h"

using namespace pathplanner;
AutoGraph::AutoGraph(std::vector<AutoNode> nodes,
		std::vector<AutoBranch> branches, std::optional<wpi::math::Pose2d> pose) : OrderedGraph(
		std::move(nodes), std::move(branches), true), m_startingPose(pose) {
	for (const auto &n : this->nodes()) {
		if (graph::blank(n.name))
			throw std::invalid_argument(
					"Missing reference on auto node " + n.id);
		graph::checkNames(n.events);
		bool hasFinished = false;
		for (size_t i : outgoing(n.id)) {
			const auto &edge = this->branches()[i];
			graph::checkTransition(edge.transition, false);
			graph::checkNames(edge.events);
			if (edge.transition.kind == TransitionKind::Finished) {
				if (hasFinished)
					throw std::invalid_argument(
							"Duplicate finished transition on " + n.id);
				hasFinished = true;
			}
		}
	}
}

AutoGraph AutoGraph::fromJson(const wpi::util::json &json) {
	graph::checkVersion(json);
	std::vector < AutoNode > nodes;
	for (const auto &n : json.at("nodes").get_array()) {
		auto type = n.at("type").get_string();
		if (type != "path" && type != "external")
			throw std::invalid_argument("Unknown auto node: " + type);
		nodes.push_back(
				{ n.at("id").get_string(),
						type == "path" ?
								AutoNodeType::Path : AutoNodeType::External,
						n.at(type == "path" ? "pathName" : "commandName").get_string(),
						graph::events(n) });
	}
	std::vector < AutoBranch > branches;
	for (const auto &b : json.at("branches").get_array()) {
		branches.push_back(
				{ b.at("id").get_string(), b.at("sourceId").get_string(), b.at(
						"targetId").get_string(), graph::transition(
						b.at("transition"), false), graph::events(b) });
	}
	const auto &pose = json.at("startingPose");
	double rotation = pose.at("rotation").get_number();
	if (!std::isfinite(rotation))
		throw std::invalid_argument("Nonfinite auto starting rotation");
	wpi::math::Pose2d start { graph::position(pose.at("position")),
			wpi::math::Rotation2d { wpi::units::radian_t { rotation } } };
	return {std::move(nodes), std::move(branches), json.at("startingPoseInitialized").get_bool() ?
		std::optional {start}: std::nullopt};
}

AutoGraph AutoGraph::fromFile(const std::filesystem::path &file) {
	try {
		return fromJson(graph::readFile(file));
	} catch (const std::exception &error) {
		throw std::runtime_error(file.string() + ": " + error.what());
	}
}
AutoGraph AutoGraph::fromAutoFile(const std::string &name) {
	return fromFile(graph::deployFile(name, false));
}

const AutoBranch* AutoGraph::select(const AutoNode &current, bool finished,
		const std::function<bool(const std::string&)> &condition) const {
	for (size_t i : outgoing(current.id)) {
		const auto &edge = branches()[i];
		if (edge.transition.kind == TransitionKind::Finished ?
				finished : condition(edge.transition.condition))
			return &edge;
	}
	return nullptr;
}
