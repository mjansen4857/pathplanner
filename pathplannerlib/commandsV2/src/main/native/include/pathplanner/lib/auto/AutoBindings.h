#pragma once

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/button/Trigger.hpp>
#include <wpi/commands2/Requirements.hpp>
#include <wpi/event/EventLoop.hpp>
#include <functional>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace pathplanner {
/** Per-robot or per-auto bindings. Copies share this registry; a new instance has fresh bindings. */
class AutoBindings {
public:
	using Factory = std::function<wpi::cmd::CommandPtr()>;
	void registerCommand(std::string name, Factory factory,
			wpi::cmd::Requirements requirements = { });
	void registerCondition(std::string name, std::function<bool()> condition);
	/** Held while a waypoint with this event is targeted. Branch markers and auto events pulse. */
	wpi::cmd::Trigger event(const std::string &name) const;
	void pulse(const std::string &name) const;
	void changeTarget(const std::vector<std::string> &previous,
			const std::vector<std::string> &next) const;
	bool condition(const std::string &name) const;
	bool hasCondition(const std::string &name) const;
	wpi::cmd::Requirements requirements(const std::string &name) const;
	std::unique_ptr<wpi::cmd::Command> create(const std::string &name) const;
private:
	friend class PathPlannerAuto;
	friend class FollowPathCommand;
	void dispatchAfter(const std::function<void()> &action) const;
	struct Binding {
		Factory factory;
		wpi::cmd::Requirements requirements;
	};
	struct State {
		std::map<std::string, Binding> commands;
		std::map<std::string, std::function<bool()>> conditions;
		wpi::EventLoop loop;
		std::string active;
		std::map<std::string, size_t> waypointHolds;
		std::deque<std::function<void(State&)>> pending;
		bool dispatching = false;
	};
	std::shared_ptr<State> state = std::make_shared<State>();
};
}
