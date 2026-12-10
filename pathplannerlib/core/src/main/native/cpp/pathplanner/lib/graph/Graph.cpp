#include "pathplanner/lib/graph/Graph.h"
#include <fstream>
#include <regex>
#include <wpi/system/Filesystem.hpp>

using namespace pathplanner;

bool graph::blank(const std::string &name) {
	return name.find_first_not_of(" \n\r\t") == std::string::npos;
}

void graph::checkNames(const std::vector<std::string> &names) {
	for (const auto &name : names)
		if (blank(name))
			throw std::invalid_argument("Empty event name");
}

void graph::checkVersion(const wpi::util::json &json) {
	const auto &version = json.at("version").get_string();
	static const std::regex pattern(
			R"(^(\d+)\.(\d+)(?:\.(\d+))?(?:-([0-9A-Za-z.-]+))?(?:\+[0-9A-Za-z.-]+)?$)");
	std::smatch match;
	if (!std::regex_match(version, match, pattern))
		throw std::invalid_argument("Invalid graph version: " + version);
	auto major = std::stoul(match[1]), minor = std::stoul(match[2]);
	if (major < 2027
			|| (major == 2027
					&& (minor < 1
							|| (minor == 1
									&& (!match[3].matched
											|| std::stoul(match[3]) == 0)
									&& match[4].matched)))) {
		throw std::invalid_argument(
				"Graph version " + version + " predates 2027.1");
	}
}

std::filesystem::path graph::deployFile(const std::string &name, bool path) {
	if (blank(name) || name.find_first_of("/\\") != std::string::npos
			|| name == "." || name == "..") {
		throw std::invalid_argument("Expected a deployed graph name: " + name);
	}
	return std::filesystem::path(wpi::filesystem::GetDeployDirectory())
			/ "pathplanner" / (path ? "paths" : "autos")
			/ (name + (path ? ".path" : ".auto"));
}

wpi::util::json graph::readFile(const std::filesystem::path &file) {
	std::ifstream stream(file);
	if (!stream)
		throw std::runtime_error("Cannot read " + file.string());
	return wpi::util::json::parse_or_throw(
			std::string(std::istreambuf_iterator<char>(stream), { }));
}

wpi::math::Translation2d graph::position(const wpi::util::json &json) {
	auto x = json.at("x").get_number(), y = json.at("y").get_number();
	if (!std::isfinite(x) || !std::isfinite(y))
		throw std::invalid_argument("Nonfinite graph position");
	return {wpi::units::meter_t {x}, wpi::units::meter_t {y}};
}

std::vector<std::string> graph::events(const wpi::util::json &json) {
	std::vector < std::string > names;
	if (json.contains("events") && !json.at("events").is_null()) {
		for (const auto &event : json.at("events").get_array())
			names.push_back(event.get_string());
	}
	checkNames (names);
	return names;
}

void graph::checkTransition(const Transition &t, bool path) {
	if ((t.kind == TransitionKind::Condition && !blank(t.condition))
			|| (path && t.kind == TransitionKind::Distance && t.distance >= 0_m
					&& std::isfinite(t.distance.value()))
			|| (!path && t.kind == TransitionKind::Finished))
		return;
	throw std::invalid_argument("Invalid graph transition");
}

Transition graph::transition(const wpi::util::json &json, bool path) {
	const auto &type = json.at("type").get_string();
	if (type == "condition")
		return Transition::when(json.at("conditionName").get_string());
	if (path && type == "distance")
		return Transition::within(
				wpi::units::meter_t { json.at("distanceMeters").get_number() });
	if (!path && type == "finished")
		return Transition::finished();
	throw std::invalid_argument("Unknown transition: " + type);
}
