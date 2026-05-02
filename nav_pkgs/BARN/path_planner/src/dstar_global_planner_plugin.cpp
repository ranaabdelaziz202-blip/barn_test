#include "path_planner/dstar_global_planner_plugin.h"

#include <pluginlib/class_list_macros.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace path_planner
{
namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEps = 1e-6;
}

bool DStarGlobalPlanner::QueueCompare::operator()(const QueueItem& a, const QueueItem& b) const
{
  if (std::fabs(a.key.k1 - b.key.k1) > kEps)
  {
    return a.key.k1 > b.key.k1;
  }
  return a.key.k2 > b.key.k2;
}

DStarGlobalPlanner::DStarGlobalPlanner()
  : initialized_(false)
  , costmap_ros_(nullptr)
  , costmap_(nullptr)
  , lethal_cost_threshold_(costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
  , unknown_traversal_cost_(1.5)
  , allow_unknown_(true)
  , width_(0)
  , height_(0)
  , start_idx_(0)
  , goal_idx_(0)
  , km_(0.0)
{
}

DStarGlobalPlanner::DStarGlobalPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros)
  : DStarGlobalPlanner()
{
  initialize(std::move(name), costmap_ros);
}

void DStarGlobalPlanner::initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros)
{
  if (initialized_)
  {
    ROS_WARN("DStarGlobalPlanner already initialized");
    return;
  }

  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();

  ros::NodeHandle private_nh("~/" + name);
  private_nh.param("lethal_cost_threshold", lethal_cost_threshold_, lethal_cost_threshold_);
  private_nh.param("unknown_traversal_cost", unknown_traversal_cost_, unknown_traversal_cost_);
  private_nh.param("allow_unknown", allow_unknown_, allow_unknown_);

  width_ = costmap_->getSizeInCellsX();
  height_ = costmap_->getSizeInCellsY();
  plan_pub_ = private_nh.advertise<nav_msgs::Path>("global_plan", 1, true);

  initialized_ = true;
  ROS_INFO("DStarGlobalPlanner initialized (optimistic unknown=%s)", allow_unknown_ ? "true" : "false");
}

bool DStarGlobalPlanner::makePlan(const geometry_msgs::PoseStamped& start,
                                  const geometry_msgs::PoseStamped& goal,
                                  std::vector<geometry_msgs::PoseStamped>& plan)
{
  plan.clear();

  if (!initialized_)
  {
    ROS_ERROR("DStarGlobalPlanner not initialized");
    return false;
  }

  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_)
  {
    ROS_ERROR("Start/goal frame mismatch. Expected %s", global_frame_.c_str());
    return false;
  }

  unsigned int start_x, start_y, goal_x, goal_y;
  if (!worldToMapSafe(start.pose.position.x, start.pose.position.y, start_x, start_y) ||
      !worldToMapSafe(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y))
  {
    ROS_WARN("Start or goal out of map bounds");
    return false;
  }

  start_idx_ = toIndex(start_x, start_y);
  goal_idx_ = toIndex(goal_x, goal_y);
  km_ = 0.0;
  g_.clear();
  rhs_.clear();
  open_lookup_.clear();
  open_list_ = std::priority_queue<QueueItem, std::vector<QueueItem>, QueueCompare>();

  rhs_[goal_idx_] = 0.0;
  const Key goal_key = calculateKey(goal_idx_);
  open_list_.push({goal_key, goal_idx_});
  open_lookup_[goal_idx_] = goal_key;

  computeShortestPath();

  if (g_.find(start_idx_) == g_.end() || !std::isfinite(g_[start_idx_]))
  {
    ROS_WARN("No D* path found to goal");
    return false;
  }

  geometry_msgs::PoseStamped current_pose = start;
  plan.push_back(current_pose);

  unsigned int current_idx = start_idx_;
  size_t watchdog = 0;
  const size_t max_steps = static_cast<size_t>(width_) * static_cast<size_t>(height_);

  while (current_idx != goal_idx_ && watchdog++ < max_steps)
  {
    const unsigned int next_idx = selectBestSuccessor(current_idx);
    if (next_idx == current_idx)
    {
      ROS_WARN("D* got stuck while extracting path");
      return false;
    }

    auto [nx, ny] = toXY(next_idx);
    geometry_msgs::PoseStamped next_pose;
    next_pose.header.frame_id = global_frame_;
    next_pose.header.stamp = ros::Time::now();
    mapToWorldPose(nx, ny, next_pose);
    plan.push_back(next_pose);
    current_idx = next_idx;
  }

  if (current_idx != goal_idx_)
  {
    ROS_WARN("D* path extraction exceeded watchdog");
    return false;
  }

  if (!plan.empty())
  {
    plan.front() = start;
    plan.back() = goal;
  }

  nav_msgs::Path path_msg;
  path_msg.header.frame_id = global_frame_;
  path_msg.header.stamp = ros::Time::now();
  path_msg.poses = plan;
  plan_pub_.publish(path_msg);
  return true;
}

bool DStarGlobalPlanner::isCellValid(int x, int y) const
{
  if (x < 0 || y < 0 || x >= static_cast<int>(width_) || y >= static_cast<int>(height_))
  {
    return false;
  }

  const unsigned char cost = costmap_->getCost(static_cast<unsigned int>(x), static_cast<unsigned int>(y));
  if (cost == costmap_2d::LETHAL_OBSTACLE || cost == costmap_2d::NO_INFORMATION)
  {
    return allow_unknown_ && cost == costmap_2d::NO_INFORMATION;
  }
  return cost < lethal_cost_threshold_;
}

bool DStarGlobalPlanner::worldToMapSafe(double wx, double wy, unsigned int& mx, unsigned int& my) const
{
  return costmap_->worldToMap(wx, wy, mx, my);
}

void DStarGlobalPlanner::mapToWorldPose(unsigned int mx, unsigned int my, geometry_msgs::PoseStamped& pose) const
{
  double wx, wy;
  costmap_->mapToWorld(mx, my, wx, wy);
  pose.pose.position.x = wx;
  pose.pose.position.y = wy;
  pose.pose.position.z = 0.0;
  pose.pose.orientation.w = 1.0;
}

unsigned int DStarGlobalPlanner::toIndex(unsigned int x, unsigned int y) const
{
  return y * width_ + x;
}

std::pair<unsigned int, unsigned int> DStarGlobalPlanner::toXY(unsigned int idx) const
{
  return {idx % width_, idx / width_};
}

std::vector<unsigned int> DStarGlobalPlanner::getNeighbors(unsigned int idx) const
{
  const auto [x, y] = toXY(idx);
  std::vector<unsigned int> neighbors;
  neighbors.reserve(8);
  for (int dx = -1; dx <= 1; ++dx)
  {
    for (int dy = -1; dy <= 1; ++dy)
    {
      if (dx == 0 && dy == 0)
      {
        continue;
      }
      const int nx = static_cast<int>(x) + dx;
      const int ny = static_cast<int>(y) + dy;
      if (!isCellValid(nx, ny))
      {
        continue;
      }
      neighbors.push_back(toIndex(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny)));
    }
  }
  return neighbors;
}

std::vector<unsigned int> DStarGlobalPlanner::getPredecessors(unsigned int idx) const
{
  return getNeighbors(idx);
}

double DStarGlobalPlanner::obstacleTraversalCost(unsigned int from_idx, unsigned int to_idx) const
{
  auto [fx, fy] = toXY(from_idx);
  auto [tx, ty] = toXY(to_idx);

  const int dx = static_cast<int>(fx) - static_cast<int>(tx);
  const int dy = static_cast<int>(fy) - static_cast<int>(ty);
  const double dist = std::hypot(static_cast<double>(dx), static_cast<double>(dy));

  const unsigned char to_cost = costmap_->getCost(tx, ty);
  if (to_cost == costmap_2d::NO_INFORMATION)
  {
    return dist * unknown_traversal_cost_;
  }
  return dist * (1.0 + 10.0 * static_cast<double>(to_cost) / 252.0);
}

DStarGlobalPlanner::Key DStarGlobalPlanner::calculateKey(unsigned int idx) const
{
  const double g = g_.count(idx) ? g_.at(idx) : kInf;
  const double rhs = rhs_.count(idx) ? rhs_.at(idx) : kInf;
  const double min_val = std::min(g, rhs);
  return {min_val + heuristic(start_idx_, idx) + km_, min_val};
}

void DStarGlobalPlanner::updateVertex(unsigned int idx)
{
  if (idx != goal_idx_)
  {
    double best_rhs = kInf;
    for (unsigned int succ : getNeighbors(idx))
    {
      const double g_succ = g_.count(succ) ? g_[succ] : kInf;
      best_rhs = std::min(best_rhs, obstacleTraversalCost(idx, succ) + g_succ);
    }
    rhs_[idx] = best_rhs;
  }

  open_lookup_.erase(idx);

  const double g = g_.count(idx) ? g_[idx] : kInf;
  const double rhs = rhs_.count(idx) ? rhs_[idx] : kInf;
  if (std::fabs(g - rhs) > kEps)
  {
    const Key key = calculateKey(idx);
    open_list_.push({key, idx});
    open_lookup_[idx] = key;
  }
}

void DStarGlobalPlanner::computeShortestPath()
{
  while (!open_list_.empty())
  {
    QueueItem top = open_list_.top();
    open_list_.pop();

    if (!open_lookup_.count(top.idx))
    {
      continue;
    }

    const Key current_lookup = open_lookup_[top.idx];
    if (!keyEqual(top.key, current_lookup))
    {
      continue;
    }

    const Key start_key = calculateKey(start_idx_);
    const double g_start = g_.count(start_idx_) ? g_[start_idx_] : kInf;
    const double rhs_start = rhs_.count(start_idx_) ? rhs_[start_idx_] : kInf;

    if (!keyLess(top.key, start_key) && std::fabs(g_start - rhs_start) <= kEps)
    {
      break;
    }

    const Key new_key = calculateKey(top.idx);
    if (keyLess(top.key, new_key))
    {
      open_list_.push({new_key, top.idx});
      open_lookup_[top.idx] = new_key;
      continue;
    }

    const double g_u = g_.count(top.idx) ? g_[top.idx] : kInf;
    const double rhs_u = rhs_.count(top.idx) ? rhs_[top.idx] : kInf;

    if (g_u > rhs_u)
    {
      g_[top.idx] = rhs_u;
      open_lookup_.erase(top.idx);
      for (unsigned int pred : getPredecessors(top.idx))
      {
        updateVertex(pred);
      }
    }
    else
    {
      g_[top.idx] = kInf;
      updateVertex(top.idx);
      for (unsigned int pred : getPredecessors(top.idx))
      {
        updateVertex(pred);
      }
    }
  }
}

unsigned int DStarGlobalPlanner::selectBestSuccessor(unsigned int idx) const
{
  double best = kInf;
  unsigned int best_idx = idx;
  for (unsigned int succ : getNeighbors(idx))
  {
    const double g_succ = g_.count(succ) ? g_.at(succ) : kInf;
    const double candidate = obstacleTraversalCost(idx, succ) + g_succ;
    if (candidate < best)
    {
      best = candidate;
      best_idx = succ;
    }
  }
  return best_idx;
}

double DStarGlobalPlanner::heuristic(unsigned int a_idx, unsigned int b_idx) const
{
  auto [ax, ay] = toXY(a_idx);
  auto [bx, by] = toXY(b_idx);
  return std::hypot(static_cast<double>(ax) - static_cast<double>(bx),
                    static_cast<double>(ay) - static_cast<double>(by));
}

bool DStarGlobalPlanner::keyLess(const Key& a, const Key& b) const
{
  if (a.k1 < b.k1 - kEps)
  {
    return true;
  }
  if (std::fabs(a.k1 - b.k1) <= kEps && a.k2 < b.k2 - kEps)
  {
    return true;
  }
  return false;
}

bool DStarGlobalPlanner::keyEqual(const Key& a, const Key& b) const
{
  return std::fabs(a.k1 - b.k1) <= kEps && std::fabs(a.k2 - b.k2) <= kEps;
}

DStarGlobalPlanner::Key DStarGlobalPlanner::topKey() const
{
  if (open_list_.empty())
  {
    return {kInf, kInf};
  }
  return open_list_.top().key;
}

}  // namespace path_planner

PLUGINLIB_EXPORT_CLASS(path_planner::DStarGlobalPlanner, nav_core::BaseGlobalPlanner)
