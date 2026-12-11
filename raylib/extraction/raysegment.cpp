// Copyright (c) 2022
// Commonwealth Scientific and Industrial Research Organisation (CSIRO)
// ABN 41 687 119 230
//
// Author: Thomas Lowe
#include "raysegment.h"
#include <nabo/nabo.h>
#include <memory>
#include "rayterrain.h"
#include <algorithm>
#include <condition_variable>
#include <cstdlib>
#include <iostream>
#include <map>
#include <mutex>
#include <unordered_map>
#include <queue>
#ifdef __GLIBC__
#include <malloc.h>
#endif

namespace ray
{
/// nodes of priority queue used in shortest path algorithm
struct QueueNode
{
//  QueueNode() {}
  QueueNode(double distance_to_ground, double score, double radius, int root, int index)
    : distance_to_ground(distance_to_ground)
    , score(score)
    , radius(radius)
    , root(root)
    , id(index)
  {}

  double distance_to_ground; // path distance to the ground
  double score;              // score is the modified edge length metric being minimised
  double radius;             // radius of the tree base, this acts as a score scale coefficient
  int root;                  // index of the root of the path
  int id;                    // index into the points_ array for this node
};

class QueueNodeComparator
{
public:
  bool operator()(const QueueNode &p1, const QueueNode &p2) { return p1.score > p2.score; }
};

/// Connect the supplied set of points @c points according to the shortest path to the ground, by filling in their
/// parent indices
/// @c distance_limit maximum distance between points that can be connected
/// @c gravity_factor controls how far laterally the shortest paths can travel
/// @c closest_node a priority queue
/// @c ground_start with an already segmented cloud: index of the first ground vertex in @c points. The ground
/// vertices then look for their neighbours among the points only, as the cloud's ground points are not there to
/// bridge them to the tree.
void connectPointsShortestPath(
  std::vector<Vertex> &points,
  std::priority_queue<QueueNode, std::vector<QueueNode>, QueueNodeComparator> &closest_node, double distance_limit,
  double gravity_factor, int ground_start = -1)
{
  // 1. get nearest neighbours
  const int search_size = std::min(20, static_cast<int>(points.size()) - 1);
  if (search_size < 1)
  {
    return;  // a single point of an instance, without ground vertices under it, has nothing to connect
  }
  Eigen::MatrixXd points_p(3, points.size());
  for (unsigned int i = 0; i < points.size(); i++)
  {
    points_p.col(i) = points[i].pos;
  }
  std::unique_ptr<Nabo::NNSearchD> nns(Nabo::NNSearchD::createKDTreeLinearHeap(points_p, 3));
  // Keep only neighbour indices for the shortest-path pass. The full
  // double-precision distance matrix costs 160 bytes per vertex; query it in
  // batches and recompute a distance from the unchanged point coordinates
  // only when an edge is actually visited.
  Eigen::MatrixXi indices(search_size, points.size());
  constexpr int batch_size = 16384;
  for (int start = 0; start < points_p.cols(); start += batch_size)
  {
    const int count = std::min(batch_size, static_cast<int>(points_p.cols()) - start);
    Eigen::MatrixXi batch_indices(search_size, count);
    Eigen::MatrixXd batch_dists2(search_size, count);
    nns->knn(points_p.middleCols(start, count), batch_indices, batch_dists2, search_size,
             kNearestNeighbourEpsilon, 0, distance_limit);
    indices.middleCols(start, count) = batch_indices;
  }
  nns.reset();
  if (ground_start > 0 && ground_start < static_cast<int>(points.size()))
  {
    const int ground_count = static_cast<int>(points.size()) - ground_start;
    // libnabo takes at most one neighbour fewer than the searched points, also for queries outside them
    const int ground_search = std::min(search_size, ground_start - 1);
    indices.rightCols(ground_count).setConstant(Nabo::NNSearchD::InvalidIndex);
    if (ground_search > 0)
    {
      const Eigen::MatrixXd tree_points = points_p.leftCols(ground_start);  // the search keeps a reference
      std::unique_ptr<Nabo::NNSearchD> point_nns(Nabo::NNSearchD::createKDTreeLinearHeap(tree_points, 3));
      Eigen::MatrixXi ground_indices(ground_search, ground_count);
      Eigen::MatrixXd ground_dists2(ground_search, ground_count);
      point_nns->knn(points_p.rightCols(ground_count), ground_indices, ground_dists2, ground_search,
                     kNearestNeighbourEpsilon, 0, distance_limit);
      indices.block(0, ground_start, ground_search, ground_count) = ground_indices;
    }
  }
  points_p.resize(0, 0);

  // 2. climb up from lowest points, this part is based on Djikstra's algorithm
  while (!closest_node.empty())
  {
    QueueNode node = closest_node.top();
    closest_node.pop();
    if (!points[node.id].visited)
    {
      // for each unvisited point, look at its nearest neighbours
      for (int i = 0; i < search_size && indices(i, node.id) != Nabo::NNSearchD::InvalidIndex; i++)
      {
        const int child = indices(i, node.id);
        const Eigen::Vector3d delta = points[child].pos - points[node.id].pos;
        const double dist2 = delta.squaredNorm();  // square distance to neighbour
        const double dist = std::sqrt(dist2);
        double new_score = 0;
        const Eigen::Vector3d dif = delta.normalized();
        Eigen::Vector3d dir(0, 0, 1);
        // estimate direction of path from parent of parent if possible
        const int ppar = points[node.id].parent;
        if (ppar != -1)
        {
          if (points[ppar].parent != -1)  // this is a bit smoother than...
          {
            dir = (points[node.id].pos - points[points[ppar].parent].pos).normalized();
          }
          else  // ..just this
          {
            dir = (points[node.id].pos - points[ppar].pos).normalized();
          }
        }
        const double d = std::max(0.001, dif.dot(dir));
        // we are looking for a minimum score, so large distances are bad, but new points in line with the
        // path direction are good
        double score = dist2 / (d * d);

        if (gravity_factor > 0.0)  // penalise paths that are hard to hold up against gravity (lateral direction)
        {
          Eigen::Vector3d to_node = points[node.id].pos - points[node.root].pos;
          to_node[2] = 0.0;
          const double lateral_sqr = to_node.squaredNorm();
          const double gravity_scale =
            1.0 + gravity_factor * lateral_sqr;  // the squaring means gravity plays little role for normal trees,
                                                 // kicking in stronger on outlier lateral ones
          score *= gravity_scale;
        }

        // scale score according to size of each tree, this prevents small trees from
        // capturing the branches of larger trees
        score /= node.radius;

        new_score = node.score + score;
        if (new_score < points[child].score)
        {
          points[child].score = new_score;
          // we also maintain the distance to ground value
          points[child].distance_to_ground = node.distance_to_ground + dist;
          points[child].parent = node.id;
          points[child].root = node.root;
          closest_node.push(
            QueueNode(points[child].distance_to_ground, points[child].score, node.radius, node.root, child));
        }
      }
      points[node.id].visited = true;
    }
  }
}

static std::vector<std::vector<int>> segmentFromGround(std::vector<Vertex> &points, const Mesh &mesh,
                                                       Eigen::Vector3d box_min, Eigen::Vector3d box_max,
                                                       double max_diameter, double distance_limit, double height_min,
                                                       double gravity_factor, bool segmented);

/// Converts a ray cloud to a set of points @c points connected by the shortest path to the ground @c mesh
/// the returned vector of index sets provides the root points for each separated tree
std::vector<std::vector<int>> getRootsAndSegment(std::vector<Vertex> &points, const Cloud &cloud, const Mesh &mesh,
                                                 double max_diameter, double distance_limit, double height_min,
                                                 double gravity_factor)
{
  // first fill in the basic attributes of the points structure
  points.reserve(cloud.ends.size());
  for (unsigned int i = 0; i < cloud.ends.size(); i++)
  {
    if (cloud.rayBounded(i))
    {
      points.push_back(Vertex(cloud.ends[i], cloud.starts[i]));
    }
  }

  Eigen::Vector3d box_min, box_max;
  cloud.calcBounds(&box_min, &box_max);
  return segmentFromGround(points, mesh, box_min, box_max, max_diameter, distance_limit, height_min, gravity_factor,
                           false);
}

namespace
{
/// The ground triangles and vertices of a mesh in square cells, so each instance takes only the terrain around it
struct TerrainCells
{
  static constexpr double cell = 5.0;
  static int64_t key(double x, double y)
  {
    return (static_cast<int64_t>(std::floor(x / cell)) << 32) ^ (static_cast<int64_t>(std::floor(y / cell)) & 0xffffffff);
  }
  std::unordered_map<int64_t, std::vector<int>> triangles, vertices;
};

/// An instance of the given segmentation: its point indices, bounds and the ground vertices under it
struct Instance
{
  std::vector<int> ids;
  Eigen::Vector3d box_min, box_max;
  int ground_start = 0;  // index in points of its first ground vertex
  int ground_count = 0;
};

/// The terrain around the box, with a margin of a cell, in the mesh's own vertex and triangle order
Mesh terrainAround(const Mesh &mesh, const TerrainCells &cells, const Eigen::Vector3d &box_min,
                   const Eigen::Vector3d &box_max)
{
  const double cell = TerrainCells::cell;
  const auto &vertices = mesh.vertices();
  const auto &triangles = mesh.indexList();
  std::vector<int> near_vertices, near_triangles;
  for (double x = std::floor(box_min[0] / cell - 1) * cell; x <= box_max[0] + cell; x += cell)
  {
    for (double y = std::floor(box_min[1] / cell - 1) * cell; y <= box_max[1] + cell; y += cell)
    {
      const int64_t key = TerrainCells::key(x + 0.5 * cell, y + 0.5 * cell);
      const auto found_vertices = cells.vertices.find(key);
      if (found_vertices != cells.vertices.end())
      {
        near_vertices.insert(near_vertices.end(), found_vertices->second.begin(), found_vertices->second.end());
      }
      const auto found_triangles = cells.triangles.find(key);
      if (found_triangles != cells.triangles.end())
      {
        near_triangles.insert(near_triangles.end(), found_triangles->second.begin(), found_triangles->second.end());
      }
    }
  }
  std::sort(near_triangles.begin(), near_triangles.end());
  near_triangles.erase(std::unique(near_triangles.begin(), near_triangles.end()), near_triangles.end());
  for (int t : near_triangles)
  {
    near_vertices.insert(near_vertices.end(), { triangles[t][0], triangles[t][1], triangles[t][2] });
  }
  std::sort(near_vertices.begin(), near_vertices.end());
  near_vertices.erase(std::unique(near_vertices.begin(), near_vertices.end()), near_vertices.end());
  Mesh local_mesh;
  std::unordered_map<int, int> local_vertex;
  for (int v : near_vertices)
  {
    local_vertex[v] = static_cast<int>(local_mesh.vertices().size());
    local_mesh.vertices().push_back(vertices[v]);
  }
  for (int t : near_triangles)
  {
    local_mesh.indexList().push_back(Eigen::Vector3i(local_vertex[triangles[t][0]], local_vertex[triangles[t][1]],
                                                     local_vertex[triangles[t][2]]));
  }
  return local_mesh;
}

/// Segment the instance from the ground mesh under it, so no path crosses into another instance. Writes only the
/// instance's own points and its ground vertices in @c points, so instances can be segmented in parallel; returns
/// the root points of each separated tree.
std::vector<std::vector<int>> segmentInstance(std::vector<Vertex> &points, std::vector<int32_t> &point_instance_ids,
                                              int32_t instance_id, const Instance &instance, const Mesh &local_mesh,
                                              double max_diameter, double distance_limit, double height_min,
                                              double gravity_factor)
{
  const std::vector<int> &ids = instance.ids;
  std::vector<Vertex> local;
  local.reserve(ids.size() + instance.ground_count);
  for (int id : ids)
  {
    local.push_back(points[id]);
  }
  std::vector<std::vector<int>> roots = segmentFromGround(local, local_mesh, instance.box_min, instance.box_max,
                                                          max_diameter, distance_limit, height_min, gravity_factor,
                                                          true);
  // local holds the instance's points, then the ground vertices under it; those join points as its roots
  const int count = static_cast<int>(ids.size());
  if (static_cast<int>(local.size()) != count + instance.ground_count)
  {
    std::cerr << "Error: instance " << instance_id << " has " << local.size() - count << " ground vertices, not "
              << instance.ground_count << std::endl;
    std::abort();
  }
  auto global = [&](int k) { return k == -1 ? -1 : (k < count ? ids[k] : instance.ground_start + k - count); };
  for (int k = 0; k < static_cast<int>(local.size()); k++)
  {
    Vertex &point = points[global(k)];
    if (k >= count)
    {
      point = local[k];
      point_instance_ids[global(k)] = instance_id;
    }
    point.parent = global(local[k].parent);
    point.root = global(local[k].root);
    point.distance_to_ground = local[k].distance_to_ground;
    point.score = local[k].score;
    point.visited = local[k].visited;
  }
  for (auto &tree_roots : roots)
  {
    for (auto &root : tree_roots)
    {
      root = global(root);
    }
  }
  return roots;
}
}  // namespace

std::vector<std::vector<int>> getRootsAndSegmentInstances(std::vector<Vertex> &points, Cloud &cloud,
                                                          const Mesh &mesh, const std::vector<int32_t> &instance_ids,
                                                          double max_diameter, double distance_limit,
                                                          double height_min, double gravity_factor,
                                                          std::vector<int32_t> &point_instance_ids)
{
  // the points keep the order of the bounded rays, as in getRootsAndSegment
  std::map<int32_t, Instance> members;
  int bounded = 0;
  for (unsigned int i = 0; i < cloud.ends.size(); i++)
  {
    if (cloud.rayBounded(i))
    {
      if (instance_ids[i] > 0)
      {
        Instance &instance = members[instance_ids[i]];
        if (instance.ids.empty())
        {
          instance.box_min = instance.box_max = cloud.ends[i];
        }
        instance.ids.push_back(bounded);
        instance.box_min = instance.box_min.cwiseMin(cloud.ends[i]);
        instance.box_max = instance.box_max.cwiseMax(cloud.ends[i]);
      }
      bounded++;
    }
  }

  const double cell = TerrainCells::cell;
  TerrainCells cells;
  const auto &vertices = mesh.vertices();
  const auto &triangles = mesh.indexList();
  for (int v = 0; v < static_cast<int>(vertices.size()); v++)
  {
    cells.vertices[TerrainCells::key(vertices[v][0], vertices[v][1])].push_back(v);
  }
  for (int t = 0; t < static_cast<int>(triangles.size()); t++)
  {
    Eigen::Vector3d lo = vertices[triangles[t][0]], hi = lo;
    for (int c = 1; c < 3; c++)
    {
      lo = lo.cwiseMin(vertices[triangles[t][c]]);
      hi = hi.cwiseMax(vertices[triangles[t][c]]);
    }
    for (double x = std::floor(lo[0] / cell) * cell; x <= hi[0]; x += cell)
    {
      for (double y = std::floor(lo[1] / cell) * cell; y <= hi[1]; y += cell)
      {
        cells.triangles[TerrainCells::key(x + 0.5 * cell, y + 0.5 * cell)].push_back(t);
      }
    }
  }

  // Each instance is segmented on its own, so in parallel. The ground vertices under each join points after its
  // points, instance by instance in ID order; counting them first places every instance's ground vertices up
  // front, so points is allocated once and each thread writes only its own part of it.
  std::vector<std::pair<const int32_t, Instance> *> instances;
  for (auto &member : members)
  {
    instances.push_back(&member);
  }
  // segmentFromGround adds the vertices of the terrain around the box that lie within the box: all are in the
  // cells that terrainAround takes, and there is terrain if those cells hold a triangle
#pragma omp parallel for schedule(dynamic, 1)
  for (int i = 0; i < static_cast<int>(instances.size()); i++)
  {
    Instance &instance = instances[i]->second;
    const Eigen::Vector3d &box_min = instance.box_min;
    const Eigen::Vector3d box_max = instance.box_max + 0.0001 * Eigen::Vector3d(1, 1, 1);
    int ground_count = 0;
    bool terrain = false;
    for (double x = std::floor(box_min[0] / cell - 1) * cell; x <= instance.box_max[0] + cell; x += cell)
    {
      for (double y = std::floor(box_min[1] / cell - 1) * cell; y <= instance.box_max[1] + cell; y += cell)
      {
        const int64_t key = TerrainCells::key(x + 0.5 * cell, y + 0.5 * cell);
        terrain = terrain || cells.triangles.count(key);
        const auto found = cells.vertices.find(key);
        if (found != cells.vertices.end())
        {
          for (int v : found->second)
          {
            ground_count += vertices[v][0] >= box_min[0] && vertices[v][1] >= box_min[1] &&
                            vertices[v][0] <= box_max[0] && vertices[v][1] <= box_max[1];
          }
        }
      }
    }
    instance.ground_count = terrain ? ground_count : 0;
  }
  int total = bounded;
  for (auto *member : instances)
  {
    member->second.ground_start = total;
    total += member->second.ground_count;
  }
  points.reserve(total);
  for (unsigned int i = 0; i < cloud.ends.size(); i++)
  {
    if (cloud.rayBounded(i))
    {
      points.push_back(Vertex(cloud.ends[i], cloud.starts[i]));
    }
  }
  points.resize(total, Vertex(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()));  // the ground vertices to come
  // the points hold the rays now, and a cloud that came segmented is not saved again
  std::vector<Eigen::Vector3d>().swap(cloud.starts);
  std::vector<double>().swap(cloud.times);
  point_instance_ids.assign(total, 0);
  for (auto *member : instances)
  {
    for (int id : member->second.ids)
    {
      point_instance_ids[id] = member->first;
    }
  }

  // memory follows the instances in work, so a thread starts one only while those hold at most an eighth of
  // all their points and ground vertices (or none, for a larger instance)
  size_t budget = 0, in_work = 0;
  for (auto *member : instances)
  {
    budget += member->second.ids.size() + member->second.ground_count;
  }
  budget /= 8;
  std::mutex mutex;
  std::condition_variable work_done;
  std::vector<std::vector<std::vector<int>>> instance_roots(instances.size());
#pragma omp parallel for schedule(dynamic, 1)
  for (int i = 0; i < static_cast<int>(instances.size()); i++)
  {
    const Instance &instance = instances[i]->second;
    const size_t size = instance.ids.size() + instance.ground_count;
    {
      std::unique_lock<std::mutex> lock(mutex);
      work_done.wait(lock, [&] { return in_work == 0 || in_work + size <= budget; });
      in_work += size;
    }
    const Mesh local_mesh = terrainAround(mesh, cells, instance.box_min, instance.box_max);
    if (!local_mesh.indexList().empty())  // else no terrain under this instance
    {
      instance_roots[i] = segmentInstance(points, point_instance_ids, instances[i]->first, instance, local_mesh,
                                          max_diameter, distance_limit, height_min, gravity_factor);
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      in_work -= size;
    }
    work_done.notify_all();
  }
#ifdef __GLIBC__
  malloc_trim(0);  // return what the threads freed, before the trees take more
#endif
  std::vector<std::vector<int>> roots_set;
  for (auto &roots : instance_roots)
  {
    for (auto &tree_roots : roots)
    {
      roots_set.push_back(std::move(tree_roots));
    }
  }
  return roots_set;
}

/// The shortest paths from the ground @c mesh to @c points within the box, and the root points of each
/// separated tree; the ground vertices are appended to @c points
static std::vector<std::vector<int>> segmentFromGround(std::vector<Vertex> &points, const Mesh &mesh,
                                                       Eigen::Vector3d box_min, Eigen::Vector3d box_max,
                                                       double max_diameter, double distance_limit, double height_min,
                                                       double gravity_factor, bool segmented)
{
  const double pixel_width = max_diameter;
  
  // Quick-Fix for Issue#48
  // https://github.com/csiro-robotics/raycloudtools/issues/48
  box_max += 0.0001*Eigen::Vector3d(1,1,1);

  std::priority_queue<QueueNode, std::vector<QueueNode>, QueueNodeComparator> closest_node;

  // also add points for every vertex on the ground mesh.
  const int roots_start = static_cast<int>(points.size());
  for (auto &vert : mesh.vertices())
  {
    if (vert[0] >= box_min[0] && vert[1] >= box_min[1] &&
        vert[0] <= box_max[0] && vert[1] <= box_max[1])
    {
      points.push_back(Vertex(vert - Eigen::Vector3d(0,0,0.01), vert + Eigen::Vector3d(0,0,0.01))); // make small vertical ray
    }
  }
  // convert the ground mesh to an easy look-up height field
  Eigen::ArrayXXd lowfield;
  mesh.toHeightField(lowfield, box_min, box_max, pixel_width);

  // set heightfield as the height of the canopy above the ground
  Eigen::ArrayXXd heightfield =
    Eigen::ArrayXXd::Constant(static_cast<int>(lowfield.rows()), static_cast<int>(lowfield.cols()), std::numeric_limits<double>::lowest());
  for (const auto &point : points)
  {
    Eigen::Vector3i index = ((point.pos - box_min) / pixel_width).cast<int>();
    heightfield(index[0], index[1]) = std::max(heightfield(index[0], index[1]), point.pos[2]);
  }
  // make heightfield relative to the ground
  for (int i = 0; i < heightfield.rows(); i++)
  {
    for (int j = 0; j < heightfield.cols(); j++)
    {
      heightfield(i, j) = std::max(1e-10, heightfield(i, j) - lowfield(i, j));
    }
  }

  // create an initial priority queue node for each root point (mesh vertex) using the
  // observed height as a scaling parameter
  for (int ind = roots_start; ind < static_cast<int>(points.size()); ind++)
  {
    points[ind].distance_to_ground = 0.0;
    points[ind].score = 0.0;
    points[ind].root = ind;
    const Eigen::Vector3i index = ((points[ind].pos - box_min) / pixel_width).cast<int>();
    closest_node.push(QueueNode(0, 0, heightfield(index[0], index[1]), ind, ind));
  }

  // perform Djikstra's shortest path to ground algorithm to fill in the parent indices in 'points'
  connectPointsShortestPath(points, closest_node, distance_limit, gravity_factor, segmented ? roots_start : -1);

  // next we want to segment the paths into separate trees. To do this we find the number of points and
  // the maximum height of points that come from each cell index
  Eigen::ArrayXXi counts =
    Eigen::ArrayXXi::Constant(static_cast<int>(heightfield.rows()), static_cast<int>(heightfield.cols()), 0);
  Eigen::ArrayXXd heights =
    Eigen::ArrayXXd::Constant(static_cast<int>(heightfield.rows()), static_cast<int>(heightfield.cols()), 0);
  for (const auto &point : points)
  {
    if (point.root == -1)
    {
      continue;
    }
    const Eigen::Vector3i index = ((points[point.root].pos - box_min) / pixel_width).cast<int>();
    counts(index[0], index[1])++;
    heights(index[0], index[1]) = std::max(heights(index[0], index[1]), point.pos[2] - lowfield(index[0], index[1]));
  }

  // in order to avoid boundary artefacts, we create a 2x2 summed array:
  Eigen::ArrayXXi sums = Eigen::ArrayXXi::Constant(static_cast<int>(counts.rows()), static_cast<int>(counts.cols()), 0);
  for (int i = 0; i < static_cast<int>(sums.rows()); i++)
  {
    for (int j = 0; j < static_cast<int>(sums.cols()); j++)
    {
      const int i2 = std::min(i + 1, static_cast<int>(sums.rows()) - 1);
      const int j2 = std::min(j + 1, static_cast<int>(sums.cols()) - 1);
      sums(i, j) = counts(i, j) + counts(i, j2) + counts(i2, j) + counts(i2, j2);
    }
  }
  // now find the best 2x2 sum for each cell:
  std::vector<Eigen::Vector2i> bests(static_cast<int>(counts.rows()) * static_cast<int>(counts.cols()));
  for (int x = 0; x < static_cast<int>(sums.rows()); x++)
  {
    for (int y = 0; y < static_cast<int>(sums.cols()); y++)
    {
      Eigen::Vector2i best_index(-1, -1);
      int largest_sum = -1;
      for (int i = std::max(0, x - 1); i <= x; i++)
      {
        for (int j = std::max(0, y - 1); j <= y; j++)
        {
          if (sums(i, j) > largest_sum)
          {
            largest_sum = sums(i, j);
            best_index = Eigen::Vector2i(i, j);
          }
        }
      }
      bests[x + sums.rows() * y] = best_index;
    }
  }
  // next we need to find the highest point for each cell....
  Eigen::ArrayXXd max_heights =
    Eigen::ArrayXXd::Constant(static_cast<int>(counts.rows()), static_cast<int>(counts.cols()), 0);
  for (int i = 0; i < static_cast<int>(sums.rows()); i++)
  {
    for (int j = 0; j < static_cast<int>(sums.cols()); j++)
    {
      Eigen::Vector2i best_index = bests[i + sums.rows() * j];
      double max_height = 0.0;
      for (int x = best_index[0]; x < std::min(best_index[0] + 2, static_cast<int>(sums.rows())); x++)
      {
        for (int y = best_index[1]; y < std::min(best_index[1] + 2, static_cast<int>(sums.cols())); y++)
        {
          if (bests[x + static_cast<int>(sums.rows()) * y] == best_index)
          {
            max_height = std::max(max_height, heights(x, y));
          }
        }
      }
      max_heights(best_index[0], best_index[1]) = max_height;
    }
  }

  // now that we have a max height for each cell, we can fill in a list of the root
  // points for each cell
  std::vector<std::vector<int>> roots_lists(sums.rows() * sums.cols());
  for (int i = roots_start; i < static_cast<int>(points.size()); i++)
  {
    const Eigen::Vector3i index = ((points[i].pos - box_min) / pixel_width).cast<int>();
    const Eigen::Vector2i best_index = bests[index[0] + static_cast<int>(sums.rows()) * index[1]];
    const double max_height = max_heights(best_index[0], best_index[1]);
    if (max_height >= height_min)
    {
      const int id = best_index[0] + static_cast<int>(sums.rows()) * best_index[1];
      roots_lists[id].push_back(i);
    }
  }

  // convert this into a contiguous form, which represents the set of
  // root points for each tree
  std::vector<std::vector<int>> roots_set;
  for (int i = 0; i < static_cast<int>(sums.rows()); i++)
  {
    for (int j = 0; j < static_cast<int>(sums.cols()); j++)
    {
      auto &roots = roots_lists[i + static_cast<int>(sums.rows()) * j];
      if (roots.size() > 0)
      {
        roots_set.push_back(roots);
      }
    }
  }

  return roots_set;
}

}  // namespace ray
