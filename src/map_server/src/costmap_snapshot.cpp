#include "map_server/costmap_snapshot.hpp"
#include "map_server/edt_2d.hpp"

namespace map_server
{
MapView makeCostmapSnapshot(const Costmap2D & costmap, double robot_radius)
{
  if (!std::isfinite(robot_radius) || robot_radius < 0) {
    throw std::invalid_argument("Invalid snapshot robot radius");
  }
  // Release the live map lock before computing the distance field.
  const Costmap2D frozen(costmap);
  const GridGeometry geometry{frozen.getSizeInCellsX(), frozen.getSizeInCellsY(),
    frozen.getResolution(), frozen.getOriginX(), frozen.getOriginY()};
  geometry.validate();
  auto statics = std::make_shared<StaticMap>();
  statics->geometry = geometry;
  statics->occupancy = {geometry, std::vector<uint8_t>(geometry.size())};
  statics->region_id = {geometry, std::vector<RegionId>(geometry.size(), INVALID_REGION)};
  auto derived = std::make_shared<DerivedMaps>();
  derived->geometry = geometry;
  derived->robot_radius_m = robot_radius;
  derived->collision_mask = {geometry, std::vector<uint8_t>(geometry.size())};
  derived->costmap = {geometry, std::vector<float>(geometry.size())};
  for (size_t i = 0; i < geometry.size(); ++i) {
    const auto cost = frozen.getCharMap()[i];
    // Unknown is blocked. Inflation costs are not raw obstacles, otherwise EDT
    // would inflate the robot footprint a second time.
    statics->occupancy.data[i] = cost >= LETHAL_OBSTACLE;
    derived->collision_mask.data[i] = cost >= INSCRIBED_INFLATED_OBSTACLE;
    // OriginSim's Eikonal solver requires positive traversal costs: free
    // space has unit cost, with a soft obstacle penalty in [0, 4].
    derived->costmap.data[i] = 1.0f + 4.0f * std::min(1.0f, cost / 252.0f);
  }
  derived->fused_obstacles = statics->occupancy;
  derived->distance_field = preciseEdt(derived->fused_obstacles);
  return MapView(std::move(statics), std::move(derived));
}
}  // namespace map_server
