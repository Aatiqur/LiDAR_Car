#include <array>
#include <mutex>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rrt_planner
{
struct Node { double x, y; int parent; double cost; };

class RRTPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer>, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    name_ = name; logger_ = node->get_logger(); clock_ = node->get_clock();
    costmap_ = costmap_ros->getCostmap(); frame_ = costmap_ros->getGlobalFrameID();
    auto dec = [&](const std::string & p, const rclcpp::ParameterValue & v) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + p, v); };
    dec("step_size", rclcpp::ParameterValue(0.15));
    dec("goal_bias", rclcpp::ParameterValue(0.10));
    dec("goal_tolerance", rclcpp::ParameterValue(0.10));
    dec("max_iterations", rclcpp::ParameterValue(30000));
    dec("max_cost", rclcpp::ParameterValue(240));
    dec("shortcut_iterations", rclcpp::ParameterValue(200));
    dec("reuse_path", rclcpp::ParameterValue(false));
    dec("start_escape_radius", rclcpp::ParameterValue(0.25));
    dec("seed", rclcpp::ParameterValue(0));
    dec("star", rclcpp::ParameterValue(false));
    dec("star_iterations", rclcpp::ParameterValue(1500));
    dec("rewire_radius", rclcpp::ParameterValue(0.40));
    dec("max_time_ms", rclcpp::ParameterValue(300.0));
    node->get_parameter(name + ".step_size", step_);
    node->get_parameter(name + ".goal_bias", bias_);
    node->get_parameter(name + ".goal_tolerance", tol_);
    node->get_parameter(name + ".max_iterations", max_iter_);
    node->get_parameter(name + ".max_cost", max_cost_);
    node->get_parameter(name + ".shortcut_iterations", shortcuts_);
    node->get_parameter(name + ".reuse_path", reuse_);
    node->get_parameter(name + ".start_escape_radius", escape_);
    node->get_parameter(name + ".star", star_);
    node->get_parameter(name + ".star_iterations", star_iter_);
    node->get_parameter(name + ".rewire_radius", rewire_);
    node->get_parameter(name + ".max_time_ms", max_ms_);
    int seed = 0; node->get_parameter(name + ".seed", seed);
    rng_.seed(seed ? static_cast<unsigned>(seed) : std::random_device{}());
    RCLCPP_INFO(logger_, "RRT configured: %s step %.2f bias %.2f max_iter %d max_cost %d shortcuts %d reuse %d",
      star_ ? "RRT*" : "RRT", step_, bias_, max_iter_, max_cost_, shortcuts_, reuse_);
  }
  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
    const double sx = start.pose.position.x, sy = start.pose.position.y;
    const double gx = goal.pose.position.x, gy = goal.pose.position.y;
    unsigned int mx, my;
    if (!costmap_->worldToMap(sx, sy, mx, my)) throw nav2_core::StartOutsideMapBounds("start outside map");
    if (!costmap_->worldToMap(gx, gy, mx, my)) throw nav2_core::GoalOutsideMapBounds("goal outside map");
    gx_ = gx; gy_ = gy;
    if (!cellOk(gx, gy, sx, sy)) throw nav2_core::GoalOccupied("goal occupied");

    // Reuse the current path while it stays valid, so a 1 Hz replan does not jump to a new random path.
    if (reuse_ && !last_.empty() && std::hypot(lastg_[0] - gx, lastg_[1] - gy) < 0.01) {
      std::size_t best = 0; double bd = 1e9;
      for (std::size_t i = 0; i < last_.size(); ++i) {
        double d = std::hypot(last_[i][0] - sx, last_[i][1] - sy);
        if (d < bd) { bd = d; best = i; }
      }
      if (bd < 0.35) {
        std::vector<std::array<double, 2>> rest; rest.push_back({sx, sy});
        rest.insert(rest.end(), last_.begin() + best + 1, last_.end());
        bool ok = true;
        for (std::size_t i = 0; i + 1 < rest.size() && ok; ++i) ok = segOk(rest[i][0], rest[i][1], rest[i + 1][0], rest[i + 1][1], sx, sy);
        if (ok && rest.size() >= 2) return toPath(rest, goal);
      }
    }

    auto t0 = std::chrono::steady_clock::now();
    const double x0 = costmap_->getOriginX(), y0 = costmap_->getOriginY();
    const double W = costmap_->getSizeInMetersX(), H = costmap_->getSizeInMetersY();
    std::uniform_real_distribution<double> ux(x0, x0 + W), uy(y0, y0 + H), u(0.0, 1.0);
    std::vector<Node> tree; tree.reserve(4096); tree.push_back({sx, sy, -1, 0.0});
    int found = -1, it = 0; double best_total = 1e18;
    for (it = 0; it < max_iter_; ++it) {
      if (it % 256 == 0 && cancel_checker()) throw nav2_core::PlannerCancelled("cancelled");
      double rx = gx, ry = gy;
      if (u(rng_) > bias_) { rx = ux(rng_); ry = uy(rng_); }
      int near = 0; double nd = 1e18;
      for (std::size_t i = 0; i < tree.size(); ++i) {
        double d = (tree[i].x - rx) * (tree[i].x - rx) + (tree[i].y - ry) * (tree[i].y - ry);
        if (d < nd) { nd = d; near = static_cast<int>(i); }
      }
      nd = std::sqrt(nd);
      if (nd < 1e-6) continue;
      double r = std::min(1.0, step_ / nd);
      double nx = tree[near].x + r * (rx - tree[near].x), ny = tree[near].y + r * (ry - tree[near].y);
      if (!segOk(tree[near].x, tree[near].y, nx, ny, sx, sy)) continue;
      int parent = near; double pc = tree[near].cost + std::hypot(nx - tree[near].x, ny - tree[near].y);
      std::vector<int> nbrs;
      if (star_) {
        for (std::size_t i = 0; i < tree.size(); ++i) {
          double d = std::hypot(tree[i].x - nx, tree[i].y - ny);
          if (d > rewire_) continue;
          nbrs.push_back(static_cast<int>(i));
          if (tree[i].cost + d < pc && segOk(tree[i].x, tree[i].y, nx, ny, sx, sy)) { pc = tree[i].cost + d; parent = static_cast<int>(i); }
        }
      }
      int id = static_cast<int>(tree.size());
      tree.push_back({nx, ny, parent, pc});
      if (star_) {
        for (int i : nbrs) {
          double d = std::hypot(tree[i].x - nx, tree[i].y - ny);
          if (i != parent && pc + d < tree[i].cost && segOk(nx, ny, tree[i].x, tree[i].y, sx, sy)) { tree[i].parent = id; tree[i].cost = pc + d; }
        }
      }
      if (std::hypot(nx - gx, ny - gy) <= std::max(tol_, step_) && segOk(nx, ny, gx, gy, sx, sy)) {
        double total = pc + std::hypot(nx - gx, ny - gy);
        if (found < 0 || total < best_total) { found = id; best_total = total; }
        if (!star_) break;
      }
      if (star_ && found >= 0) {
        if (it >= star_iter_) break;
        if (std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() > max_ms_) break;
      }
    }
    if (found < 0) throw nav2_core::NoValidPathCouldBeFound("RRT: no path after max iterations");
    std::vector<std::array<double, 2>> pts; pts.push_back({gx, gy});
    for (int i = found; i >= 0; i = tree[i].parent) pts.push_back({tree[i].x, tree[i].y});
    std::reverse(pts.begin(), pts.end());
    double rawlen = len(pts); std::size_t rawn = pts.size();
    // Random shortcutting so the differential drive can follow the path.
    for (int k = 0; k < shortcuts_ && pts.size() > 2; ++k) {
      std::uniform_int_distribution<std::size_t> pick(0, pts.size() - 1);
      std::size_t a = pick(rng_), b = pick(rng_);
      if (a > b) std::swap(a, b);
      if (b - a < 2) continue;
      if (segOk(pts[a][0], pts[a][1], pts[b][0], pts[b][1], sx, sy)) pts.erase(pts.begin() + a + 1, pts.begin() + b);
    }
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    // Densify to costmap resolution.
    std::vector<std::array<double, 2>> dense;
    const double ds = costmap_->getResolution();
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      double L = std::hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]);
      int n = std::max(1, static_cast<int>(L / ds));
      for (int j = 0; j < n; ++j) dense.push_back({pts[i][0] + (pts[i + 1][0] - pts[i][0]) * j / n, pts[i][1] + (pts[i + 1][1] - pts[i][1]) * j / n});
    }
    dense.push_back(pts.back());
    last_ = dense; lastg_ = {gx, gy};
    RCLCPP_INFO(logger_, "RRT_PLAN iters=%d tree=%zu raw_pts=%zu raw_len=%.3f short_len=%.3f ms=%.3f", it, tree.size(), rawn, rawlen, len(dense), ms);
    return toPath(dense, goal);
  }

private:
  double len(const std::vector<std::array<double, 2>> & p) const
  {
    double L = 0; for (std::size_t i = 0; i + 1 < p.size(); ++i) L += std::hypot(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]); return L;
  }
  bool cellOk(double x, double y, double sx, double sy) const
  {
    unsigned int mx, my;
    if (!costmap_->worldToMap(x, y, mx, my)) return false;
    unsigned char c = costmap_->getCost(mx, my);
    if (c == nav2_costmap_2d::NO_INFORMATION) return false;
    if (c == nav2_costmap_2d::LETHAL_OBSTACLE) return false;
    if (std::hypot(x - sx, y - sy) < escape_ || std::hypot(x - gx_, y - gy_) < escape_) return true;   // let the robot leave an inflated start and reach an inflated goal; lethal is still refused
    return static_cast<int>(c) <= max_cost_;
  }
  bool segOk(double x1, double y1, double x2, double y2, double sx, double sy) const
  {
    double L = std::hypot(x2 - x1, y2 - y1); int n = std::max(1, static_cast<int>(L / (costmap_->getResolution() * 0.5)));
    for (int i = 0; i <= n; ++i) { double t = static_cast<double>(i) / n; if (!cellOk(x1 + t * (x2 - x1), y1 + t * (y2 - y1), sx, sy)) return false; }
    return true;
  }
  nav_msgs::msg::Path toPath(const std::vector<std::array<double, 2>> & p, const geometry_msgs::msg::PoseStamped & goal) const
  {
    nav_msgs::msg::Path path; path.header.stamp = clock_->now(); path.header.frame_id = frame_;
    for (std::size_t i = 0; i < p.size(); ++i) {
      geometry_msgs::msg::PoseStamped s; s.header = path.header; s.pose.position.x = p[i][0]; s.pose.position.y = p[i][1];
      if (i + 1 < p.size()) { double y = std::atan2(p[i + 1][1] - p[i][1], p[i + 1][0] - p[i][0]); s.pose.orientation.z = std::sin(y / 2); s.pose.orientation.w = std::cos(y / 2); }
      else s.pose.orientation = goal.pose.orientation;
      path.poses.push_back(s);
    }
    return path;
  }
  std::string name_, frame_; rclcpp::Logger logger_{rclcpp::get_logger("RRTPlanner")}; rclcpp::Clock::SharedPtr clock_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  double step_{0.15}, bias_{0.1}, tol_{0.1}, escape_{0.25}; int max_iter_{30000}, max_cost_{240}, shortcuts_{200}; bool reuse_{false};
  double gx_{0.0}, gy_{0.0}, rewire_{0.4}, max_ms_{300.0}; bool star_{false}; int star_iter_{1500};
  std::mt19937 rng_; std::vector<std::array<double, 2>> last_; std::array<double, 2> lastg_{{0, 0}};
};
}  // namespace rrt_planner
PLUGINLIB_EXPORT_CLASS(rrt_planner::RRTPlanner, nav2_core::GlobalPlanner)
