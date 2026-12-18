#include "RobotContainer.h"
#include <wpi/commands2/Commands.hpp>

RobotContainer::RobotContainer() {
  m_bindings.registerCondition("TakeLeft", [this] { return m_takeLeft.Get(); });
  m_bindings.event("TeleopMidpoint").OnTrue(wpi::cmd::Print("Teleop path midpoint"));
  m_bindings.registerCommand("Collect", [] { return wpi::cmd::Print("Collect"); });
  m_bindings.event("Halfway").OnTrue(wpi::cmd::Print("Halfway to pickup"));
}

wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
  return m_builder.buildAuto("Example Auto", true);
}

wpi::cmd::CommandPtr RobotContainer::GetTeleopPathCommand() {
  using pathplanner::PathBranch;
  using pathplanner::PathNode;
  auto fork = PathNode::translation(-4_m, 0_m);
  auto finish = PathNode::pose(-1_m, 0_m, {}).withEndTolerance(0.05_m, 2_deg);
  auto path = pathplanner::PathPlannerPath::startAt(PathNode::translation(-6_m, 0_m))
      .withWaypoint(fork)
      .withBranch(PathBranch::from(fork).to(PathNode::translation(-3_m, 1_m))
          .withCondition("TakeLeft")
          .withWaypoint(PathNode::translation(-2_m, 2_m), 0.6_m)
          .withEventAt(0.5, "TeleopMidpoint")
          .withWaypoint(finish))
      .withBranch(PathBranch::from(fork).to(PathNode::translation(-3_m, -1_m))
          .withHandoffDistance(0.3_m)
          .withWaypoint(PathNode::translation(-2_m, -2_m), 0.6_m)
          .withEventAt(0.5, "TeleopMidpoint")
          .withWaypoint(finish))
      .build();
  return m_builder.followPath(path);
}
