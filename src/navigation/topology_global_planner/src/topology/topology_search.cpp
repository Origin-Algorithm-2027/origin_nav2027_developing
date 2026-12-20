#include "topology_global_planner/topology_global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace topology_global_planner
{

TopologySearchResult TopologyGlobalPlanner::searchTopology(
  const std::string & start_region, const std::string & goal_region,
  const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
  const std::set<Leg> & blocked, double memory_now_s) const
{
  // 不合并同一区域的不同入口。某个出口到下一入口受阻时，可从另一出口接近。
  // 按 (拓扑总成本, 估计总距离) 排序，距离仅用于同成本选路。
  using Score = std::pair<double, double>;
  using Item = std::pair<Score, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<Score> best(2 * connectors_.size(), {inf, inf});
  std::vector<int> parent(best.size(), START);
  const auto distance = [](Point2D a, Point2D b) {
      return std::hypot(a.x - b.x, a.y - b.y);
    };
  const Point2D origin{start.pose.position.x, start.pose.position.y};
  const Point2D target{goal.pose.position.x, goal.pose.position.y};
  const auto regionAt = [&](int state) -> const std::string & {
      if (state == START) {return start_region;}
      const auto & c = connectors_[state / 2];
      return state % 2 ? c.from : c.to;
    };

  Score goal_score{inf, inf};
  int last = GOAL;
  open.push({{0.0, 0.0}, START});
  while (!open.empty()) {
    if (cancel_checker_()) {throw std::runtime_error("规划任务已撤销");}
    const auto [score, state] = open.top();
    open.pop();
    if (state == GOAL) {break;}
    if (state != START && score != best[state]) {continue;}
    const auto & region = regionAt(state);
    Point2D position = origin;
    if (state != START) {
      const auto & c = connectors_[state / 2];
      position = state % 2 ? c.portal_start : c.portal_end;
    }
    if (region == goal_region) {
      if (!blocked.count({state, GOAL})) {
        // 末段距离也参与同代价比较。
        const Score total{score.first, score.second + distance(position, target)};
        if (total < goal_score) {
          goal_score = total;
          last = state;
          open.push({total, GOAL});
        }
      }
      continue;
    }
    const auto it = graph_.find(region);
    if (it == graph_.end()) {continue;}
    for (const auto & edge : it->second) {
      const int index = edge.connector_index;
      if (state != START && state / 2 == index) {continue;}  // 禁止立即沿原通道折返
      const auto & c = connectors_[index];
      const bool forward = c.from == region;
      const int next = directedId(index, forward);
      if (blocked.count({state, next}) || blocked.count({next, next})) {continue;}
      const auto & entry = forward ? c.portal_start : c.portal_end;
      const auto & exit = forward ? c.portal_end : c.portal_start;
      const double penalty = connectorBlockedPenalty(next, memory_now_s);
      const Score candidate{score.first + edge.cost + penalty,
        score.second + distance(position, entry) + distance(entry, exit)};
      if (candidate < best[next]) {
        best[next] = candidate;
        parent[next] = state;
        open.push({candidate, next});
      }
    }
  }

  if (last == GOAL) {return {};}
  TopologySearchResult result;
  result.success = true;
  for (int state = last; state != START; state = parent[state]) {
    result.region_path.push_back(regionAt(state));
    result.connector_indices.push_back(state / 2);
  }
  result.region_path.push_back(start_region);
  std::reverse(result.region_path.begin(), result.region_path.end());
  std::reverse(result.connector_indices.begin(), result.connector_indices.end());
  return result;
}
}  // namespace topology_global_planner
