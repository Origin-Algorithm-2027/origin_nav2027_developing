#pragma once
#include "map_server/grid.hpp"
#include <optional>
namespace map_server
{
struct StaticMap
{
  GridGeometry geometry;
  BinaryGrid occupancy;
  RegionGrid region_id;
  std::optional<Grid<float>> height, depth;
};
} // namespace map_server
