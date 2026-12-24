// Ray* for ROS 1 (branch "main", 2024): calls to the global planner plugin class.
#include "../runner.hpp"

#include <costmap_2d/cost_values.h>
#include <costmap_2d/costmap_2d.h>
#include <raystar/raystar.h>
#include <ros/ros.h>

namespace {

runner::Answer plan(const reference::World& w, runner::Pt s, runner::Pt g, int k, bool) {
  static int calls = 0;
  costmap_2d::Costmap2D costmap(unsigned(w.w), unsigned(w.h), 1.0, 0.0, 0.0);
  for (int y = 0; y < w.h; ++y) {
    for (int x = 0; x < w.w; ++x) {
      costmap.setCost(unsigned(x), unsigned(y),
                      w.blocked(x, y) ? costmap_2d::LETHAL_OBSTACLE : costmap_2d::FREE_SPACE);
    }
  }
  const std::string name = "raystar" + std::to_string(++calls);
  ros::param::set("~/" + name + "/num_of_holonomic_paths", k);
  raystar::Raystar planner(name, &costmap, "map");
  geometry_msgs::PoseStamped start;
  start.header.frame_id = "map";
  start.pose.orientation.w = 1.0;
  geometry_msgs::PoseStamped goal = start;
  // The planner takes the index of the cell of a pose as the point itself.
  start.pose.position.x = s.x + 0.5;
  start.pose.position.y = s.y + 0.5;
  goal.pose.position.x = g.x + 0.5;
  goal.pose.position.y = g.y + 0.5;
  std::vector<geometry_msgs::PoseStamped> first;
  runner::Answer a;
  a.ok = planner.makePlan(start, goal, first);
  a.message = a.ok ? "ok" : "makePlan returned false";
  a.map_ms = planner.map_time_ms_;
  a.ms = planner.map_time_ms_ + planner.plan_time_ms_;
  for (const auto& solution : planner.path_solutions_) {
    reference::Path p;
    for (const auto& q : solution.path_) p.push_back({q.first, q.second});
    a.paths.push_back(p);
    a.costs.push_back(solution.path_cost_);
  }
  return a;
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "raystar_bench", ros::init_options::AnonymousName);
  ros::NodeHandle node;
  try {
    return runner::run("ros1", plan, nullptr, argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 2;
  }
}
