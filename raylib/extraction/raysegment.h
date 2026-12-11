// Copyright (c) 2022
// Commonwealth Scientific and Industrial Research Organisation (CSIRO)
// ABN 41 687 119 230
//
// Author: Thomas Lowe
#ifndef RAYLIB_RAYSEGMENT_H
#define RAYLIB_RAYSEGMENT_H

#include "../raycloud.h"
#include "../raymesh.h"
#include "../rayutils.h"
#include "raylib/raylibconfig.h"


namespace ray
{

/// Vertex structure used in shortest path algorithm
struct RAYLIB_EXPORT Vertex
{
  Vertex(const Eigen::Vector3d &pos, const Eigen::Vector3d &start)
    : pos(pos), start(start)
    , parent(-1)
    , root(-1)
    , distance_to_ground(std::numeric_limits<double>::max())
    , distance_to_end(0.0)
    , score(std::numeric_limits<double>::max())
    , visited(false)
  {}
  Eigen::Vector3d pos;
  Eigen::Vector3d start;
  int parent, root;
  double distance_to_ground;
  double distance_to_end;
  double score;
  bool visited;
};

/// Converts a ray cloud to a set of points @c points connected by the shortest path to the ground @c mesh
/// the returned vector of index sets provides the root points for each separated tree
/// @c height_min minimum height that counts as a tree
/// @c max_diameter maximum diameter of a tree trunk
/// @c distance_limit maximum distance between points that can be connected
/// @c gravity_factor controls how far laterally the shortest paths can travel
std::vector<std::vector<int>> RAYLIB_EXPORT getRootsAndSegment(std::vector<Vertex> &points, const Cloud &cloud, const Mesh &mesh,
                                                               double max_diameter, double distance_limit, double height_min,
                                                               double gravity_factor);

/// getRootsAndSegment for a cloud that is already segmented: @c instance_ids holds one ID per ray of @c cloud,
/// and each instance with ID > 0 is segmented on its own from the ground mesh under it, so no shortest path
/// crosses into another instance. The ground vertices of each instance are appended to @c points;
/// @c point_instance_ids gets the instance ID of every entry of @c points (0 for none). The instances are segmented
/// in parallel, with the output of one thread. The ray starts and times of @c cloud are released once @c points
/// holds them.
std::vector<std::vector<int>> RAYLIB_EXPORT getRootsAndSegmentInstances(
  std::vector<Vertex> &points, Cloud &cloud, const Mesh &mesh, const std::vector<int32_t> &instance_ids,
  double max_diameter, double distance_limit, double height_min, double gravity_factor,
  std::vector<int32_t> &point_instance_ids);

}  // namespace ray
#endif  // RAYLIB_RAYSEGMENT_H