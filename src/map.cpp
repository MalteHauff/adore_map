/********************************************************************************
 * Copyright (c) 2025 Contributors to the Eclipse Foundation
 *
 * See the NOTICE file(s) distributed with this work for additional
 * information regarding copyright ownership.
 *
 * This program and the accompanying materials are made available under the
 * terms of the Eclipse Public License 2.0 which is available at
 * https://www.eclipse.org/legal/epl-2.0
 *
 * SPDX-License-Identifier: EPL-2.0
 ********************************************************************************/

#include "adore_map/map.hpp"

#include "adore_map/helpers.hpp"

namespace adore
{
namespace map
{

double
Map::get_lane_speed_limit( size_t lane_id ) const
{
  // Use find() to search for the lane_id
  auto it = lanes.find( lane_id );
  if( it != lanes.end() )
  {
    const auto& lane        = it->second;
    double      speed_limit = lane->get_speed_limit();
    return speed_limit;
  }

  return 13.6;
}

bool Map::is_motorway_lane( size_t lane_id ) const
{
  auto lit = lanes.find( lane_id );
  if(lit == lanes.end() )
  {
    return false; // Lane not found, return false
  }
  const auto& lane = *lit->second;
  auto rit = roads.find( lane.road_id );
  if(rit == roads.end() )
  {
    return false; // Road not found, return false
  }
  return rit->second.category == RoadCategory::motorway;
}

bool Map::is_branch_lane( size_t lane_id ) const
{
  size_t out = 0, in = 0;
  for( const auto& c : lane_graph.all_connections )
  {
    if(c.connection_type == PARALLEL) continue;
    if( c.from_id == lane_id ) ++out;
    if( c.to_id == lane_id ) ++in;
    if( out > 1 || in > 1 ) return true;
  }
  return false;
}
std::vector<size_t>
Map::get_parallel_lanes(size_t lane_id) const
{
  std::vector<size_t> out;

  for(const auto& c : lane_graph.all_connections)
  {
    if(c.connection_type != PARALLEL) continue;

    if(c.from_id == lane_id) out.push_back(c.to_id);
    if(c.to_id   == lane_id) out.push_back(c.from_id);
  }

  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
  return out;
}

std::vector<size_t>
Map::get_right_parallel_lanes(size_t lane_id) const
{
  std::vector<size_t> out;

  auto base_it = lanes.find(lane_id);
  if(base_it == lanes.end()) return out;
  const auto& base_lane = *base_it->second;

  for(size_t neigh_id : get_parallel_lanes(lane_id))
  {
    auto it = lanes.find(neigh_id);
    if(it == lanes.end()) continue;
    const auto& neigh_lane = *it->second;

    // Same direction already guaranteed by MapLoader's PARALLEL creation,
    // but keep it robust.
    if(base_lane.left_of_reference != neigh_lane.left_of_reference)
      continue;

    // Heuristic:
    // left_of_reference == true  -> driving direction opposite reference
    //                              right side means smaller lateral index,
    // but you do not store lane numbers.
    // Without a lane index, the safest practical approximation is:
    // return all parallel lanes and let lane type scoring choose.
    out.push_back(neigh_id);
  }

  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
  return out;
}

bool
Map::is_parking_lane(size_t lane_id) const
{
  auto it = lanes.find(lane_id);
  if(it == lanes.end()) return false;
  return it->second->type == LaneType::parking;
}

LaneType Map::type_of_lane(size_t lane_id)const
{
  {
  auto it = lanes.find(lane_id);
  if(it == lanes.end()) return none;
  return it->second->type;
}
}


bool
Map::is_shoulder_lane(size_t lane_id) const
{
  auto it = lanes.find(lane_id);
  if(it == lanes.end()) return false;
  return it->second->type == LaneType::shoulder;
}

bool
Map::is_low_speed_lane(size_t lane_id) const
{
  return get_lane_speed_limit(lane_id) <= DRIVING_SPEED_LIMIT_TOWN + 1e-3;
}

std::vector<size_t>
Map::get_nearby_lane_ids(const MapPoint& p, double radius) const
{
  std::vector<MapPoint> nearby_points;
  quadtree.query_range(p, radius,nearby_points);
  std::vector<size_t> out;
  out.reserve(nearby_points.size());
  for(const auto& q : nearby_points){
    if(lanes.find(q.parent_id) == lanes.end()){
      continue;
    }
    out.push_back(q.parent_id);
  }

  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(),out.end()), out.end());
  return out;
}


} // namespace map
} // namespace adore
