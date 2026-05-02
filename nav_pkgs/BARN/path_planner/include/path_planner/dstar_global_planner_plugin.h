#ifndef PATH_PLANNER_DSTAR_GLOBAL_PLANNER_PLUGIN_H_
#define PATH_PLANNER_DSTAR_GLOBAL_PLANNER_PLUGIN_H_

#include <costmap_2d/costmap_2d_ros.h>
#include <costmap_2d/cost_values.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_core/base_global_planner.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf2/utils.h>

#include <map>
#include <queue>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace path_planner
{

class DStarGlobalPlanner : public nav_core::BaseGlobalPlanner
{
public:
  DStarGlobalPlanner();
  DStarGlobalPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros);
  ~DStarGlobalPlanner() override = default;

  void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) override;
  bool makePlan(const geometry_msgs::PoseStamped& start,
                const geometry_msgs::PoseStamped& goal,
                std::vector<geometry_msgs::PoseStamped>& plan) override;

private:
  struct Key
  {
    double k1;
    double k2;
  };

  struct QueueItem
  {
    Key key;
    unsigned int idx;
  };

  struct QueueCompare
  {
    bool operator()(const QueueItem& a, const QueueItem& b) const;
  };

  bool isCellValid(int x, int y) const;
  bool worldToMapSafe(double wx, double wy, unsigned int& mx, unsigned int& my) const;
  void mapToWorldPose(unsigned int mx, unsigned int my, geometry_msgs::PoseStamped& pose) const;
  unsigned int toIndex(unsigned int x, unsigned int y) const;
  std::pair<unsigned int, unsigned int> toXY(unsigned int idx) const;
  std::vector<unsigned int> getNeighbors(unsigned int idx) const;
  std::vector<unsigned int> getPredecessors(unsigned int idx) const;

  double obstacleTraversalCost(unsigned int from_idx, unsigned int to_idx) const;
  Key calculateKey(unsigned int idx) const;
  void updateVertex(unsigned int idx);
  void computeShortestPath();
  unsigned int selectBestSuccessor(unsigned int idx) const;
  double heuristic(unsigned int a_idx, unsigned int b_idx) const;
  bool keyLess(const Key& a, const Key& b) const;
  bool keyEqual(const Key& a, const Key& b) const;
  Key topKey() const;

  bool initialized_;
  costmap_2d::Costmap2DROS* costmap_ros_;
  costmap_2d::Costmap2D* costmap_;
  ros::Publisher plan_pub_;
  std::string global_frame_;

  double lethal_cost_threshold_;
  double unknown_traversal_cost_;
  bool allow_unknown_;

  unsigned int width_;
  unsigned int height_;

  unsigned int start_idx_;
  unsigned int goal_idx_;
  double km_;

  std::unordered_map<unsigned int, double> g_;
  std::unordered_map<unsigned int, double> rhs_;
  std::priority_queue<QueueItem, std::vector<QueueItem>, QueueCompare> open_list_;
  std::unordered_map<unsigned int, Key> open_lookup_;
};

}  // namespace path_planner

#endif  // PATH_PLANNER_DSTAR_GLOBAL_PLANNER_PLUGIN_H_
