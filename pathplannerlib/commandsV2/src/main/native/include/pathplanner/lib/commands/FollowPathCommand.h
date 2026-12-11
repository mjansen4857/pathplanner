#pragma once
#include "pathplanner/lib/controllers/SwerveMotion.h"
#include "pathplanner/lib/auto/AutoBindings.h"
#include <wpi/commands2/CommandHelper.hpp>
#include <wpi/commands2/Command.hpp>

namespace pathplanner {
class FollowPathCommand: public wpi::cmd::CommandHelper<wpi::cmd::Command,
		FollowPathCommand> {
public:
	using MotionFactory = std::function<SwerveMotion()>;
	FollowPathCommand(MotionFactory make, AutoBindings bindings,
			wpi::cmd::Requirements requirements) : m_make(std::move(make)), m_bindings(
			std::move(bindings)) {
		AddRequirements(requirements);
	}
	void Initialize() override {
		m_bindings.dispatchAfter([this] {
			m_motion.emplace(m_make());
		});
	}
	void Execute() override {
		m_bindings.dispatchAfter([this] {
			m_motion->tick();
		});
	}
	bool IsFinished() override {
		return m_motion->isFinished();
	}
	void End(bool) override {
		m_bindings.dispatchAfter([this] {
			if (m_motion) {
				m_motion->stop();
				m_motion.reset();
			}
		});
	}
private:
	MotionFactory m_make;
	AutoBindings m_bindings;
	std::optional<SwerveMotion> m_motion;
};
}
