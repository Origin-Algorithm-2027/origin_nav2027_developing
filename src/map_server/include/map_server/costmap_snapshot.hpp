#pragma once

#include "map_server/costmap_2d.hpp"
#include "map_server/map_view.hpp"

namespace map_server
{
// Freeze the legacy costmap for the OriginSim planner. Freshness remains the
// responsibility of CostmapClient; this view is used only during one plan.
MapView makeCostmapSnapshot(const Costmap2D & costmap, double robot_radius);
}  // namespace map_server
