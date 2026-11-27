#ifndef MCL_3DL_STATIC_OUTLIER_FILTER_HPP_
#define MCL_3DL_STATIC_OUTLIER_FILTER_HPP_

#include <pcl/common/point_tests.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace mcl_3dl
{
struct StaticOutlierFilterConfig
{
  double voxel_size = 0.05;
  double cluster_tolerance = 0.25;
  int min_cluster_voxels = 5;
  double vertical_support_radius = 0.12;
  double vertical_support_span = 0.25;
  double vertical_support_max_gap = 0.60;

  void validate() const
  {
    for (const double v : {voxel_size, cluster_tolerance, vertical_support_radius,
        vertical_support_span, vertical_support_max_gap}) {
      if (!std::isfinite(v) || v <= 0.0) {
        throw std::invalid_argument("static_outlier_filter distances must be positive and finite");
      }
    }
    if (voxel_size < 1e-4 || cluster_tolerance < voxel_size ||
        vertical_support_max_gap < vertical_support_span || min_cluster_voxels < 2) {
      throw std::invalid_argument("invalid static_outlier_filter resolution or support limits");
    }
  }
};

struct StaticOutlierFilterStats
{
  std::size_t input_points = 0, invalid_points = 0, occupied_voxels = 0;
  std::size_t removed_points = 0, removed_voxels = 0, removed_regions = 0;
  std::size_t coherent_regions_kept = 0, vertical_regions_kept = 0;
};

namespace static_outlier_detail
{
struct VoxelKey
{
  std::int64_t x, y, z;
  bool operator==(const VoxelKey& other) const
  {return x == other.x && y == other.y && z == other.z;}
};
struct VoxelHash
{
  std::size_t operator()(const VoxelKey& k) const
  {
    auto h = std::hash<std::int64_t>{}(k.x);
    for (const auto v : {k.y, k.z}) {
      const auto b = std::hash<std::int64_t>{}(v);
      h ^= b + 0x9e3779b9 + (h << 6) + (h >> 2);
    }
    return h;
  }
};
struct Accumulator
{
  double x = 0.0, y = 0.0, z = 0.0;
  std::size_t count = 0;
};
}  // namespace static_outlier_detail

// Run after low-obstacle filtering and before the final publication voxel grid.
// Support is measured in occupied voxels, so repeated identical returns cannot
// turn a single isolated sample into a well-supported obstacle. Retained regions
// emit their ORIGINAL samples, preserving wall corners and obstacle bottoms.
inline pcl::PointCloud<pcl::PointXYZ> filterStaticOutliers(
  const pcl::PointCloud<pcl::PointXYZ>& input,
  const StaticOutlierFilterConfig& config,
  StaticOutlierFilterStats& stats)
{
  config.validate();
  stats = StaticOutlierFilterStats{};
  stats.input_points = input.size();
  pcl::PointCloud<pcl::PointXYZ> output;
  output.header = input.header;
  std::unordered_map<static_outlier_detail::VoxelKey, std::size_t,
                     static_outlier_detail::VoxelHash> lookup;
  std::vector<static_outlier_detail::Accumulator> cells;
  const auto invalid = std::numeric_limits<std::size_t>::max();
  std::vector<std::size_t> sample_cell(input.size(), invalid);
  for (std::size_t i = 0; i < input.size(); ++i) {
    const auto& p = input[i];
    if (!pcl::isFinite(p)) {++stats.invalid_points; continue;}
    const static_outlier_detail::VoxelKey key{
      static_cast<std::int64_t>(std::floor(p.x / config.voxel_size)),
      static_cast<std::int64_t>(std::floor(p.y / config.voxel_size)),
      static_cast<std::int64_t>(std::floor(p.z / config.voxel_size))};
    const auto entry = lookup.emplace(key, cells.size());
    if (entry.second) {cells.emplace_back();}
    sample_cell[i] = entry.first->second;
    auto& cell = cells[sample_cell[i]];
    cell.x += p.x; cell.y += p.y; cell.z += p.z; ++cell.count;
  }
  stats.occupied_voxels = cells.size();
  if (cells.empty()) {return output;}
  pcl::PointCloud<pcl::PointXYZ>::Ptr proxy(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr xy(new pcl::PointCloud<pcl::PointXYZ>);
  for (const auto& cell : cells) {
    proxy->push_back(pcl::PointXYZ(cell.x / cell.count, cell.y / cell.count, cell.z / cell.count));
    xy->push_back(pcl::PointXYZ(cell.x / cell.count, cell.y / cell.count, 0.0f));
  }
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  tree->setInputCloud(proxy);
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
  extraction.setClusterTolerance(config.cluster_tolerance + 1e-6);
  extraction.setMinClusterSize(1);
  extraction.setMaxClusterSize(static_cast<int>(proxy->size()));
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(proxy);
  std::vector<pcl::PointIndices> clusters;
  extraction.extract(clusters);
  pcl::KdTreeFLANN<pcl::PointXYZ> xy_tree;
  xy_tree.setInputCloud(xy);
  std::vector<bool> keep(cells.size(), true);
  for (const auto& cluster : clusters) {
    if (cluster.indices.size() >= static_cast<std::size_t>(config.min_cluster_voxels)) {
      ++stats.coherent_regions_kept;
      continue;
    }
    bool vertical_support = false;
    for (const int i : cluster.indices) {
      std::vector<int> neighbors;
      std::vector<float> distances;
      xy_tree.radiusSearch((*xy)[i], config.vertical_support_radius, neighbors, distances);
      double low = (*proxy)[i].z, high = low;
      for (const int j : neighbors) {
        const double z = (*proxy)[j].z;
        if (std::abs(z - (*proxy)[i].z) <= config.vertical_support_max_gap + 1e-6) {
          low = std::min(low, z);
          high = std::max(high, z);
        }
      }
      // This also bridges gaps in a thin post that would fail a simple radius
      // neighbor-count filter. Distant ceilings do not support a floor speckle.
      if (high - low >= config.vertical_support_span - 1e-6) {
        vertical_support = true;
        break;
      }
    }
    if (vertical_support) {++stats.vertical_regions_kept; continue;}
    ++stats.removed_regions;
    stats.removed_voxels += cluster.indices.size();
    for (const int i : cluster.indices) {keep[i] = false;}
  }
  output.reserve(input.size());
  for (std::size_t i = 0; i < input.size(); ++i) {
    if (sample_cell[i] == invalid) {continue;}
    if (keep[sample_cell[i]]) {output.push_back(input[i]);}
    else {++stats.removed_points;}
  }
  return output;
}
}  // namespace mcl_3dl
#endif  // MCL_3DL_STATIC_OUTLIER_FILTER_HPP_
