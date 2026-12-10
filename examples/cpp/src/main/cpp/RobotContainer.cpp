#include "RobotContainer.h"
#include <wpi/commands2/Commands.hpp>

RobotContainer::RobotContainer() {
  m_bindings.registerCommand("Collect", [] { return wpi::cmd::Print("Collect"); });
  m_bindings.event("Halfway").OnTrue(wpi::cmd::Print("Halfway to pickup"));
}

wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
  return m_builder.buildAuto("Example Auto", true);
}
