#include "RobotContainer.h"
#include <pathplanner/lib/path/PathConstraints.h>
#include <pathplanner/lib/pathfinding/Pathfinding.h>
#include <random>
#include <utility>
#include <wpi/commands2/Commands.hpp>
#include <wpi/fields/fields.hpp>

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
  using pathplanner::PathConstraints;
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
  // Load the planner at startup, but pick a new goal each time pathfinding runs.
  pathplanner::Pathfinding::ensureInitialized();
  const auto field = wpi::fields::GetField(wpi::fields::FieldId::FRC_2026_REBUILT_WELDED);
  auto pathfind = wpi::cmd::Defer(
      [this, length = field.GetLength(), width = field.GetWidth(),
       random = std::mt19937{std::random_device{}()}]() mutable {
        std::uniform_real_distribution<double> sample(-0.5, 0.5);
        const wpi::math::Pose2d goal{length * sample(random), width * sample(random),
                                    wpi::math::Rotation2d{360_deg * sample(random)}};
        m_swerve.ShowPathfindingTarget(goal);
        return m_builder.pathfindToPose(
            goal, PathConstraints{3_mps, 540_deg_per_s, 720_deg_per_s_sq});
      },
      {&m_swerve});
  return wpi::cmd::Either(std::move(pathfind), m_builder.followPath(path),
                          [this] { return m_runPathfinding.Get(); });
}
