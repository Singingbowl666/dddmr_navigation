#ifndef MCL_3DL_STATIC_OBSTACLE_FILTER_HPP_
#define MCL_3DL_STATIC_OBSTACLE_FILTER_HPP_

#include <pcl/common/point_tests.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace mcl_3dl
{
struct StaticObstacleFilterConfig
{
  double max_height = 0.20;
  double height_margin = 0.02;
  double ground_tolerance = 0.03;
  double ground_search_radius = 0.45;
  double ground_height_band = 0.20;
  double ground_fit_tolerance = 0.10;
  double max_ground_slope = 1.0;
  double cluster_tolerance = 0.25;
  double column_size = 0.10;
  double max_vertical_gap = 0.60;
  int min_ground_points = 6;
  int min_cluster_points = 6;

  void validate() const
  {
    for (const double value : {max_height, ground_tolerance, ground_search_radius,
        ground_height_band, ground_fit_tolerance, max_ground_slope,
        cluster_tolerance, column_size, max_vertical_gap}) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("low_obstacle_filter distances/slopes must be positive and finite");
      }
    }
    if (!std::isfinite(height_margin) || height_margin < 0.0 ||
        max_height - height_margin <= ground_tolerance ||
        min_ground_points < 3 || min_cluster_points < 1) {
      throw std::invalid_argument("invalid low_obstacle_filter height margin or support counts");
    }
  }
};

struct StaticObstacleFilterStats
{
  std::size_t input_points = 0, invalid_points = 0, ground_points_removed = 0;
  std::size_t low_points_removed = 0, low_regions_removed = 0;
  std::size_t tall_regions_kept = 0, uncertain_regions_kept = 0;
  std::size_t unsupported_points = 0;
};

namespace static_obstacle_detail
{
// All queries are in the already transformed map frame. The XY tree avoids
// rejecting the floor merely because the obstacle is far above it.
class GroundSurface
{
public:
  GroundSurface(const pcl::PointCloud<pcl::PointXYZ>& ground,
                const StaticObstacleFilterConfig& config) : config_(config)
  {
    xy_.reset(new pcl::PointCloud<pcl::PointXYZ>);
    for (const auto& p : ground) {
      if (!pcl::isFinite(p)) {continue;}
      ground_.push_back(p);
      xy_->push_back(pcl::PointXYZ(p.x, p.y, 0.0f));
    }
    if (!xy_->empty()) {tree_.setInputCloud(xy_);}
  }

  bool heightAt(const pcl::PointXYZ& point, double& height)
  {
    if (xy_->empty()) {return false;}
    std::vector<int> indices;
    std::vector<float> distances;
    tree_.radiusSearch(pcl::PointXYZ(point.x, point.y, 0.0f),
                       config_.ground_search_radius, indices, distances);
    // Choose a nearby floor below the point. At coincident XY locations, the
    // highest supported floor below the point is used, keeping floors separate.
    int anchor = -1;
    float nearest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < indices.size(); ++i) {
      const auto& p = ground_[indices[i]];
      if (p.z > point.z + config_.ground_tolerance) {continue;}
      if (distances[i] < nearest - 1e-7f ||
          (std::abs(distances[i] - nearest) <= 1e-7f &&
           (anchor < 0 || p.z > ground_[anchor].z))) {
        anchor = indices[i];
        nearest = distances[i];
      }
    }
    if (anchor < 0) {return false;}
    std::vector<int> support;
    for (const int i : indices) {
      if (std::abs(ground_[i].z - ground_[anchor].z) <= config_.ground_height_band) {
        support.push_back(i);
      }
    }
    Eigen::Vector3d plane = Eigen::Vector3d::Zero();
    for (int iteration = 0; iteration < 2; ++iteration) {
      if (support.size() < static_cast<std::size_t>(config_.min_ground_points)) {return false;}
      Eigen::Matrix3d matrix = Eigen::Matrix3d::Zero();
      Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
      for (const int i : support) {
        const auto& p = ground_[i];
        const Eigen::Vector3d row(p.x - point.x, p.y - point.y, 1.0);
        const double weight = 1.0 / (0.01 + row.head<2>().squaredNorm());
        matrix.noalias() += weight * row * row.transpose();
        rhs.noalias() += weight * row * p.z;
      }
      const Eigen::LDLT<Eigen::Matrix3d> fit(matrix);
      if (fit.info() != Eigen::Success || fit.vectorD().minCoeff() < 1e-8) {return false;}
      plane = fit.solve(rhs);
      if (!plane.allFinite() || plane.head<2>().norm() > config_.max_ground_slope) {return false;}
      std::vector<int> inliers;
      for (const int i : support) {
        const auto& p = ground_[i];
        const double z = plane[0] * (p.x - point.x) + plane[1] * (p.y - point.y) + plane[2];
        if (std::abs(p.z - z) <= config_.ground_fit_tolerance) {inliers.push_back(i);}
      }
      // A discontinuous/ambiguous floor is retained rather than explained away
      // by a plane fitted to only a small subset of the nearby terrain.
      if (inliers.size() < static_cast<std::size_t>(config_.min_ground_points) ||
          inliers.size() * 4 < support.size() * 3) {return false;}
      support.swap(inliers);
    }
    height = plane[2];
    return true;
  }

private:
  const StaticObstacleFilterConfig& config_;
  pcl::PointCloud<pcl::PointXYZ> ground_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr xy_;
  pcl::KdTreeFLANN<pcl::PointXYZ> tree_;
};

struct Column
{
  std::int64_t x, y;
  bool operator==(const Column& other) const {return x == other.x && y == other.y;}
};
struct ColumnHash
{
  std::size_t operator()(const Column& column) const
  {
    const auto a = std::hash<std::int64_t>{}(column.x);
    const auto b = std::hash<std::int64_t>{}(column.y);
    return a ^ (b + 0x9e3779b9 + (a << 6) + (a >> 2));
  }
};
}  // namespace static_obstacle_detail

// Keep original obstacle samples until the publisher's final voxel filter.
// Only regions confidently supported by ground and wholly below the cutoff are
// removed. A retained tall region keeps its low points as collision evidence.
inline pcl::PointCloud<pcl::PointXYZ> filterStaticObstacles(
  const pcl::PointCloud<pcl::PointXYZ>& map,
  const pcl::PointCloud<pcl::PointXYZ>& ground,
  const StaticObstacleFilterConfig& config,
  StaticObstacleFilterStats& stats)
{
  config.validate();
  stats = StaticObstacleFilterStats{};
  stats.input_points = map.size();
  static_obstacle_detail::GroundSurface surface(ground, config);
  pcl::PointCloud<pcl::PointXYZ>::Ptr candidates(new pcl::PointCloud<pcl::PointXYZ>);
  std::vector<double> heights, floors;
  for (const auto& p : map) {
    if (!pcl::isFinite(p)) {++stats.invalid_points; continue;}
    double floor = 0.0;
    double height = std::numeric_limits<double>::quiet_NaN();
    if (surface.heightAt(p, floor)) {
      height = p.z - floor;
      if (std::abs(height) <= config.ground_tolerance) {
        ++stats.ground_points_removed;
        continue;
      }
      if (height < -config.ground_tolerance) {height = std::numeric_limits<double>::quiet_NaN();}
    }
    if (!std::isfinite(height)) {++stats.unsupported_points;}
    candidates->push_back(p);
    heights.push_back(height);
    floors.push_back(floor);
  }
  pcl::PointCloud<pcl::PointXYZ> output;
  output.header = map.header;
  if (candidates->empty()) {return output;}

  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  tree->setInputCloud(candidates);
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
  extraction.setClusterTolerance(config.cluster_tolerance);
  extraction.setMinClusterSize(1);
  extraction.setMaxClusterSize(static_cast<int>(candidates->size()));
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(candidates);
  std::vector<pcl::PointIndices> clusters;
  extraction.extract(clusters);
  std::vector<std::size_t> parent(clusters.size()), labels(candidates->size());
  std::iota(parent.begin(), parent.end(), 0);
  const auto root = [&parent](std::size_t i) {
    while (parent[i] != i) {parent[i] = parent[parent[i]]; i = parent[i];}
    return i;
  };
  for (std::size_t c = 0; c < clusters.size(); ++c) {
    for (const int i : clusters[c].indices) {labels[i] = c;}
  }
  // Associate vertical pieces sharing an XY column and the same floor. This
  // preserves a box/leg's bottom even when its upper surface has a scan gap.
  struct ColumnPart {double floor, bottom, top; std::size_t label;};
  std::unordered_map<static_obstacle_detail::Column,
    std::vector<ColumnPart>, static_obstacle_detail::ColumnHash> columns;
  for (std::size_t i = 0; i < candidates->size(); ++i) {
    if (!std::isfinite(heights[i])) {continue;}
    const auto& p = (*candidates)[i];
    const static_obstacle_detail::Column key{
      static_cast<std::int64_t>(std::floor(p.x / config.column_size)),
      static_cast<std::int64_t>(std::floor(p.y / config.column_size))};
    auto& parts = columns[key];
    bool matched = false;
    for (auto& part : parts) {
      if (part.label == labels[i] && std::abs(part.floor - floors[i]) <= config.ground_height_band) {
        part.bottom = std::min(part.bottom, heights[i]);
        part.top = std::max(part.top, heights[i]);
        matched = true;
        break;
      }
    }
    if (!matched) {parts.push_back({floors[i], heights[i], heights[i], labels[i]});}
  }
  for (const auto& column : columns) {
    const auto& parts = column.second;
    for (std::size_t i = 0; i < parts.size(); ++i) {
      for (std::size_t j = i + 1; j < parts.size(); ++j) {
        const double gap = std::max(parts[i].bottom, parts[j].bottom) -
                           std::min(parts[i].top, parts[j].top);
        // Do not attach a low obstacle to a distant ceiling just because they
        // share XY coordinates. Only bridge bounded gaps on the same floor.
        if (std::abs(parts[i].floor - parts[j].floor) <= config.ground_height_band &&
            gap <= config.max_vertical_gap) {
          parent[root(parts[i].label)] = root(parts[j].label);
        }
      }
    }
  }
  struct Region {std::size_t count = 0; double top = 0.0; bool uncertain = false;};
  std::vector<Region> regions(clusters.size());
  for (std::size_t i = 0; i < candidates->size(); ++i) {
    auto& region = regions[root(labels[i])];
    ++region.count;
    if (!std::isfinite(heights[i])) {region.uncertain = true;}
    else {region.top = std::max(region.top, heights[i]);}
  }
  std::vector<bool> remove(regions.size(), false);
  for (std::size_t i = 0; i < regions.size(); ++i) {
    const auto& r = regions[i];
    if (!r.count) {continue;}
    if (r.top > config.max_height - config.height_margin + 1e-6) {
      ++stats.tall_regions_kept;
    } else if (r.uncertain || r.count < static_cast<std::size_t>(config.min_cluster_points)) {
      ++stats.uncertain_regions_kept;
    } else {
      remove[i] = true;
      ++stats.low_regions_removed;
      stats.low_points_removed += r.count;
    }
  }
  output.reserve(candidates->size() - stats.low_points_removed);
  for (std::size_t i = 0; i < candidates->size(); ++i) {
    if (!remove[root(labels[i])]) {output.push_back((*candidates)[i]);}
  }
  return output;
}
}  // namespace mcl_3dl
#endif  // MCL_3DL_STATIC_OBSTACLE_FILTER_HPP_
