#include <catch2/catch_session.hpp>
#include <catch2/catch_test_macros.hpp>
#include <pathplanner/lib/graph/AutoGraph.h>
#include <pathplanner/lib/path/PathPlannerPath.h>
#include <wpi/hal/HAL.h>

TEST_CASE("The example starts at the first pickup waypoint") {
  auto deploy = std::filesystem::path(__FILE__).parent_path().parent_path().parent_path() /
                "main/deploy/pathplanner";
  auto graph = pathplanner::AutoGraph::fromFile(deploy / "autos/Example Auto.auto");
  REQUIRE(graph.startingPose());
  REQUIRE(graph.root().type == pathplanner::AutoNodeType::Path);
  auto first = pathplanner::PathPlannerPath::fromFile(deploy / "paths" / (graph.root().name + ".path"));
  CHECK(first.root().waypoint.position == graph.startingPose()->Translation());
}

int main(int argc, char** argv) {
  HAL_Initialize();
  return Catch::Session().run(argc, argv);
}
