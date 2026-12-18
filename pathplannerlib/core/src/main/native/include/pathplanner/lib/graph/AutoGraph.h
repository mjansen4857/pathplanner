#pragma once

#include "pathplanner/lib/graph/Graph.h"
#include <functional>

namespace pathplanner {
enum class AutoNodeType {
	Path, External
};
struct AutoNode {
	std::string id;
	AutoNodeType type;
	std::string name;
	std::vector<std::string> events;
};
struct AutoBranch {
	std::string id, sourceId, targetId;
	Transition transition;
	std::vector<std::string> events;
};

class AutoGraph: public graph::OrderedGraph<AutoNode, AutoBranch> {
public:
	AutoGraph(std::vector<AutoNode> nodes, std::vector<AutoBranch> branches,
			std::optional<wpi::math::Pose2d> startingPose = { });
	static AutoGraph fromJson(const wpi::util::json &json);
	static AutoGraph fromFile(const std::filesystem::path &file);
	static AutoGraph fromAutoFile(const std::string &name);
	const std::optional<wpi::math::Pose2d>& startingPose() const {
		return m_startingPose;
	}

	/** First eligible outgoing branch in file order, or null while waiting. */
	const AutoBranch* select(const AutoNode &current, bool finished,
			const std::function<bool(const std::string&)> &condition) const;
private:
	std::optional<wpi::math::Pose2d> m_startingPose;
};
}
