#pragma once

#include <cmath>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/util/json.hpp>

namespace pathplanner {
enum class TransitionKind {
	Distance, Condition, Finished
};

struct Transition {
	TransitionKind kind;
	wpi::units::meter_t distance { };
	std::string condition;
	static Transition within(wpi::units::meter_t meters) {
		return {TransitionKind::Distance, meters, {}};
	}
	static Transition when(std::string name) {
		return {TransitionKind::Condition, {}, std::move(name)};
	}
	static Transition finished() {
		return {TransitionKind::Finished, {}, {}};
	}
};

namespace graph {
bool blank(const std::string &name);
void checkNames(const std::vector<std::string> &names);
void checkTransition(const Transition &transition, bool path);
void checkVersion(const wpi::util::json &json);
wpi::util::json readFile(const std::filesystem::path &file);
std::filesystem::path deployFile(const std::string &name, bool path);
wpi::math::Translation2d position(const wpi::util::json &json);
Transition transition(const wpi::util::json &json, bool path);
std::vector<std::string> events(const wpi::util::json &json);

/** A validated directed acyclic graph. Outgoing edge indices retain file order. */
template<class Node, class Branch>
class OrderedGraph {
public:
	const std::vector<Node>& nodes() const {
		return m_nodes;
	}
	const std::vector<Branch>& branches() const {
		return m_branches;
	}
	const Node& root() const {
		return m_nodes.at(m_root);
	}
	const Node& node(const std::string &id) const {
		return m_nodes.at(m_indices.at(id));
	}
	const std::vector<size_t>& outgoing(const std::string &id) const {
		return m_outgoing.at(m_indices.at(id));
	}

protected:
	std::vector<size_t> m_topologicalOrder;

	OrderedGraph(std::vector<Node> nodes, std::vector<Branch> branches,
			bool allowEmpty = false) : m_nodes(std::move(nodes)), m_branches(
			std::move(branches)), m_outgoing(m_nodes.size()) {
		std::unordered_set < std::string > ids;
		for (size_t i = 0; i < m_nodes.size(); ++i) {
			const auto &id = m_nodes[i].id;
			if (blank(id) || !ids.insert(id).second)
				throw std::invalid_argument(
						"Invalid or duplicate graph ID: " + id);
			m_indices.emplace(id, i);
		}
		std::vector < size_t > incoming(m_nodes.size());
		for (size_t i = 0; i < m_branches.size(); ++i) {
			const auto &edge = m_branches[i];
			if (blank(edge.id) || !ids.insert(edge.id).second
					|| !m_indices.contains(edge.sourceId)
					|| !m_indices.contains(edge.targetId))
				throw std::invalid_argument("Invalid graph branch: " + edge.id);
			m_outgoing[m_indices.at(edge.sourceId)].push_back(i);
			++incoming[m_indices.at(edge.targetId)];
		}
		if (allowEmpty && m_nodes.empty())
			return;
		auto &ready = m_topologicalOrder;
		for (size_t i = 0; i < incoming.size(); ++i)
			if (!incoming[i])
				ready.push_back(i);
		if (ready.size() != 1)
			throw std::invalid_argument("Graph requires exactly one root");
		m_root = ready.front();
		for (size_t i = 0; i < ready.size(); ++i) {
			for (auto edge : m_outgoing[ready[i]]) {
				size_t next = m_indices.at(m_branches[edge].targetId);
				if (--incoming[next] == 0)
					ready.push_back(next);
			}
		}
		if (ready.size() != m_nodes.size())
			throw std::invalid_argument("Cycle in graph");
	}

private:
	std::vector<Node> m_nodes;
	std::vector<Branch> m_branches;
	std::unordered_map<std::string, size_t> m_indices;
	std::vector<std::vector<size_t>> m_outgoing;
	size_t m_root = 0;
};
}
}
