/*
 * Copyright (c) 2016-2020, the mcl_3dl authors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the copyright holder nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */


#include "rclcpp/rclcpp.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>

#include <pcl/io/pcd_io.h>

#include <pcl_conversions/pcl_conversions.h>

#include <pcl/common/transforms.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
/*voxel*/
#include <pcl/filters/voxel_grid.h>
#include <mcl_3dl/static_obstacle_filter.hpp>
#include <mcl_3dl/static_outlier_filter.hpp>

class PCLPublisherNode : public rclcpp::Node {

  public:
    PCLPublisherNode(std::string name);

  private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_map_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr map_info_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr session_ground_pub_;

    double map_rotate_around_x_, map_rotate_around_y_, map_rotate_around_z_;
    double map_translate_x_, map_translate_y_, map_translate_z_;
    double ground_rotate_around_x_, ground_rotate_around_y_, ground_rotate_around_z_;
    double ground_translate_x_, ground_translate_y_, ground_translate_z_;
    
    double map_down_sample_, ground_down_sample_;
    bool low_obstacle_filter_enabled_;
    mcl_3dl::StaticObstacleFilterConfig low_obstacle_filter_;
    bool static_outlier_filter_enabled_;
    mcl_3dl::StaticOutlierFilterConfig static_outlier_filter_;

    std::string package_share_directory_, map_dir_, ground_dir_, global_frame_;
};

PCLPublisherNode::PCLPublisherNode(std::string name): Node(name){

  package_share_directory_ = ament_index_cpp::get_package_share_directory("mcl_3dl");

  this->declare_parameter("map_dir", rclcpp::ParameterValue(""));
  rclcpp::Parameter map_dir = this->get_parameter("map_dir");
  map_dir_ = map_dir.as_string();
  RCLCPP_INFO(this->get_logger(), "map_dir: %s", map_dir_.c_str());

  this->declare_parameter("ground_dir", rclcpp::ParameterValue(""));
  rclcpp::Parameter ground_dir = this->get_parameter("ground_dir");
  ground_dir_ = ground_dir.as_string();
  RCLCPP_INFO(this->get_logger(), "ground_dir: %s", ground_dir_.c_str());

  this->declare_parameter("global_frame", rclcpp::ParameterValue("map"));
  rclcpp::Parameter global_frame = this->get_parameter("global_frame");
  global_frame_ = global_frame.as_string();
  RCLCPP_INFO(this->get_logger(), "global_frame: %s", global_frame_.c_str());

  this->declare_parameter("map_rotate_around_x", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter map_rotate_around_x = this->get_parameter("map_rotate_around_x");
  map_rotate_around_x_ = map_rotate_around_x.as_double();
  RCLCPP_INFO(this->get_logger(), "map_rotate_around_x: %.2f", map_rotate_around_x_);

  this->declare_parameter("map_rotate_around_y", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter map_rotate_around_y = this->get_parameter("map_rotate_around_y");
  map_rotate_around_y_ = map_rotate_around_y.as_double();
  RCLCPP_INFO(this->get_logger(), "map_rotate_around_y: %.2f", map_rotate_around_y_);

  this->declare_parameter("map_rotate_around_z", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter map_rotate_around_z = this->get_parameter("map_rotate_around_z");
  map_rotate_around_z_ = map_rotate_around_z.as_double();
  RCLCPP_INFO(this->get_logger(), "map_rotate_around_z: %.2f", map_rotate_around_z_);

  this->declare_parameter("map_translate_x", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter map_translate_x = this->get_parameter("map_translate_x");
  map_translate_x_ = map_translate_x.as_double();
  RCLCPP_INFO(this->get_logger(), "map_translate_x: %.2f", map_translate_x_);

  this->declare_parameter("map_translate_y", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter map_translate_y = this->get_parameter("map_translate_y");
  map_translate_y_ = map_translate_y.as_double();
  RCLCPP_INFO(this->get_logger(), "map_translate_y: %.2f", map_translate_y_);

  this->declare_parameter("map_translate_z", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter map_translate_z = this->get_parameter("map_translate_z");
  map_translate_z_ = map_translate_z.as_double();
  RCLCPP_INFO(this->get_logger(), "map_translate_z: %.2f", map_translate_z_);

  this->declare_parameter("ground_rotate_around_x", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter ground_rotate_around_x = this->get_parameter("ground_rotate_around_x");
  ground_rotate_around_x_ = ground_rotate_around_x.as_double();
  RCLCPP_INFO(this->get_logger(), "ground_rotate_around_x: %.2f", ground_rotate_around_x_);

  this->declare_parameter("ground_rotate_around_y", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter ground_rotate_around_y = this->get_parameter("ground_rotate_around_y");
  ground_rotate_around_y_ = ground_rotate_around_y.as_double();
  RCLCPP_INFO(this->get_logger(), "ground_rotate_around_y: %.2f", ground_rotate_around_y_);

  this->declare_parameter("ground_rotate_around_z", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter ground_rotate_around_z = this->get_parameter("ground_rotate_around_z");
  ground_rotate_around_z_ = ground_rotate_around_z.as_double();
  RCLCPP_INFO(this->get_logger(), "ground_rotate_around_z: %.2f", ground_rotate_around_z_);

  this->declare_parameter("ground_translate_x", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter ground_translate_x = this->get_parameter("ground_translate_x");
  ground_translate_x_ = ground_translate_x.as_double();
  RCLCPP_INFO(this->get_logger(), "ground_translate_x: %.2f", ground_translate_x_);

  this->declare_parameter("ground_translate_y", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter ground_translate_y = this->get_parameter("ground_translate_y");
  ground_translate_y_ = ground_translate_y.as_double();
  RCLCPP_INFO(this->get_logger(), "ground_translate_y: %.2f", ground_translate_y_);

  this->declare_parameter("ground_translate_z", rclcpp::ParameterValue(0.0));
  rclcpp::Parameter ground_translate_z = this->get_parameter("ground_translate_z");
  ground_translate_z_ = ground_translate_z.as_double();
  RCLCPP_INFO(this->get_logger(), "ground_translate_z: %.2f", ground_translate_z_);

  this->declare_parameter("map_down_sample", rclcpp::ParameterValue(0.2));
  rclcpp::Parameter map_down_sample = this->get_parameter("map_down_sample");
  map_down_sample_ = map_down_sample.as_double();
  RCLCPP_INFO(this->get_logger(), "map_down_sample: %.2f", map_down_sample_);

  this->declare_parameter("ground_down_sample", rclcpp::ParameterValue(0.3));
  rclcpp::Parameter ground_down_sample = this->get_parameter("ground_down_sample");
  ground_down_sample_ = ground_down_sample.as_double();
  RCLCPP_INFO(this->get_logger(), "ground_down_sample: %.2f", ground_down_sample_);
  
  if (!std::isfinite(map_down_sample_) || map_down_sample_ <= 0.0 ||
      !std::isfinite(ground_down_sample_) || ground_down_sample_ <= 0.0) {
    throw std::invalid_argument("map_down_sample and ground_down_sample must be positive and finite");
  }
  low_obstacle_filter_enabled_ = declare_parameter<bool>("low_obstacle_filter.enabled", false);
  const auto declare_filter_double = [this](const std::string& key, double& value) {
    value = declare_parameter<double>("low_obstacle_filter." + key, value);
  };
  declare_filter_double("max_height", low_obstacle_filter_.max_height);
  declare_filter_double("height_margin", low_obstacle_filter_.height_margin);
  declare_filter_double("ground_tolerance", low_obstacle_filter_.ground_tolerance);
  declare_filter_double("ground_search_radius", low_obstacle_filter_.ground_search_radius);
  declare_filter_double("ground_height_band", low_obstacle_filter_.ground_height_band);
  declare_filter_double("ground_fit_tolerance", low_obstacle_filter_.ground_fit_tolerance);
  declare_filter_double("max_ground_slope", low_obstacle_filter_.max_ground_slope);
  declare_filter_double("cluster_tolerance", low_obstacle_filter_.cluster_tolerance);
  declare_filter_double("column_size", low_obstacle_filter_.column_size);
  declare_filter_double("max_vertical_gap", low_obstacle_filter_.max_vertical_gap);
  const auto declare_filter_count = [this](const std::string& key, int& value) {
    const auto count = declare_parameter<int64_t>("low_obstacle_filter." + key, value);
    if (count < 1 || count > std::numeric_limits<int>::max()) {
      throw std::invalid_argument("invalid low_obstacle_filter support count");
    }
    value = static_cast<int>(count);
  };
  declare_filter_count("min_ground_points", low_obstacle_filter_.min_ground_points);
  declare_filter_count("min_cluster_points", low_obstacle_filter_.min_cluster_points);
  low_obstacle_filter_.validate();
  static_outlier_filter_enabled_ = declare_parameter<bool>("static_outlier_filter.enabled", false);
  const auto declare_outlier_double = [this](const std::string& key, double& value) {
    value = declare_parameter<double>("static_outlier_filter." + key, value);
  };
  declare_outlier_double("voxel_size", static_outlier_filter_.voxel_size);
  declare_outlier_double("cluster_tolerance", static_outlier_filter_.cluster_tolerance);
  declare_outlier_double("vertical_support_radius", static_outlier_filter_.vertical_support_radius);
  declare_outlier_double("vertical_support_span", static_outlier_filter_.vertical_support_span);
  declare_outlier_double("vertical_support_max_gap", static_outlier_filter_.vertical_support_max_gap);
  const auto support_count = declare_parameter<int64_t>("static_outlier_filter.min_cluster_voxels", 5);
  if (support_count < 2 || support_count > std::numeric_limits<int>::max()) {
    throw std::invalid_argument("invalid static_outlier_filter.min_cluster_voxels");
  }
  static_outlier_filter_.min_cluster_voxels = static_cast<int>(support_count);
  static_outlier_filter_.validate();

  // Preserve the existing latched point-cloud interfaces.
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  pub_map_ = create_publisher<sensor_msgs::msg::PointCloud2>("mapcloud", qos);
  pub_ground_ = create_publisher<sensor_msgs::msg::PointCloud2>("mapground", qos);
  pcl::PointCloud<pcl::PointXYZ>::Ptr map_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointXYZ>::Ptr map_ground(new pcl::PointCloud<pcl::PointXYZ>);
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(map_dir_, *map_cloud) < 0) {
    throw std::runtime_error("Couldn't read map pcd: " + map_dir_);
  }
  const bool ground_loaded = pcl::io::loadPCDFile<pcl::PointXYZ>(ground_dir_, *map_ground) >= 0;
  if (!ground_loaded) {
    RCLCPP_ERROR(get_logger(), "Couldn't read ground pcd; obstacle regions will be retained");
  }
  const auto transform_cloud = [this](pcl::PointCloud<pcl::PointXYZ>& cloud,
      double rx, double ry, double rz, double tx, double ty, double tz) {
    Eigen::Affine3f transform = Eigen::Affine3f::Identity();
    transform.translation() << tx, ty, tz;
    if (std::abs(rx) > 0.01) {transform.rotate(Eigen::AngleAxisf(rx, Eigen::Vector3f::UnitX()));}
    if (std::abs(ry) > 0.01) {transform.rotate(Eigen::AngleAxisf(ry, Eigen::Vector3f::UnitY()));}
    if (std::abs(rz) > 0.01) {transform.rotate(Eigen::AngleAxisf(rz, Eigen::Vector3f::UnitZ()));}
    pcl::transformPointCloud(cloud, cloud, transform);
    cloud.is_dense = false;
    std::vector<int> valid;
    pcl::removeNaNFromPointCloud(cloud, cloud, valid);
    cloud.header.frame_id = global_frame_;
  };
  transform_cloud(*map_cloud, map_rotate_around_x_, map_rotate_around_y_, map_rotate_around_z_,
                  map_translate_x_, map_translate_y_, map_translate_z_);
  transform_cloud(*map_ground, ground_rotate_around_x_, ground_rotate_around_y_, ground_rotate_around_z_,
                  ground_translate_x_, ground_translate_y_, ground_translate_z_);
  // Filtering uses both original-resolution clouds before either voxel filter.
  if (low_obstacle_filter_enabled_) {
    const auto begin = std::chrono::steady_clock::now();
    mcl_3dl::StaticObstacleFilterStats stats;
    *map_cloud = mcl_3dl::filterStaticObstacles(*map_cloud, *map_ground, low_obstacle_filter_, stats);
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    RCLCPP_INFO(get_logger(),
      "Static obstacle filter: height=%.2f margin=%.2f input=%zu ground_removed=%zu "
      "low_removed=%zu low_regions=%zu tall_regions=%zu uncertain_regions=%zu "
      "unsupported=%zu retained=%zu time=%.3f s",
      low_obstacle_filter_.max_height, low_obstacle_filter_.height_margin, stats.input_points,
      stats.ground_points_removed, stats.low_points_removed, stats.low_regions_removed,
      stats.tall_regions_kept, stats.uncertain_regions_kept, stats.unsupported_points,
      map_cloud->size(), seconds);
  }
  if (static_outlier_filter_enabled_) {
    const auto begin = std::chrono::steady_clock::now();
    mcl_3dl::StaticOutlierFilterStats stats;
    *map_cloud = mcl_3dl::filterStaticOutliers(*map_cloud, static_outlier_filter_, stats);
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    RCLCPP_INFO(get_logger(),
      "Static outlier filter: input=%zu voxels=%zu removed=%zu removed_regions=%zu "
      "coherent_regions=%zu vertical_regions=%zu retained=%zu time=%.3f s",
      stats.input_points, stats.occupied_voxels, stats.removed_points, stats.removed_regions,
      stats.coherent_regions_kept, stats.vertical_regions_kept, map_cloud->size(), seconds);
  }
  const auto downsample = [](pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, double size) {
    if (cloud->empty()) {return;}
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    voxel.setLeafSize(size, size, size);
    voxel.filter(*cloud);
  };
  downsample(map_cloud, map_down_sample_);
  downsample(map_ground, ground_down_sample_);
  const auto publish = [](const pcl::PointCloud<pcl::PointXYZ>& cloud,
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher) {
    pcl::PointCloud<pcl::PointXYZI> intensity_cloud;
    pcl::copyPointCloud(cloud, intensity_cloud);
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(intensity_cloud, msg);
    publisher->publish(msg);
  };
  RCLCPP_INFO(get_logger(), "Publishing static map: %zu obstacle points, %zu ground points",
              map_cloud->size(), map_ground->size());
  publish(*map_cloud, pub_map_);
  if (ground_loaded) {publish(*map_ground, pub_ground_);}
  const auto session = declare_parameter<std::string>("map_session_id", "");
  const auto map_id = declare_parameter<std::string>("map_id", "");
  if (!session.empty() && ground_loaded && !map_ground->empty()) {
    const auto topic = "/navigation_maps/s" + session + "/ground";
    session_ground_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic, qos);
    publish(*map_ground, session_ground_pub_);
    map_info_pub_ = create_publisher<std_msgs::msg::String>("navigation_map_info", qos);
    std_msgs::msg::String message;
    message.data = session + "|" + map_id + "|" + topic;
    map_info_pub_->publish(message);
  }

}

int main(int argc, char** argv) {

  rclcpp::init(argc, argv);
  std::shared_ptr<PCLPublisherNode> PP;
  try {
    PP = std::make_shared<PCLPublisherNode>("pcl_publisher");
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("pcl_publisher"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(PP);
  executor.spin();
  rclcpp::shutdown();  
  return 0;
}
