#include <mcl_3dl/static_obstacle_filter.hpp>
#include <mcl_3dl/static_outlier_filter.hpp>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using Config = mcl_3dl::StaticObstacleFilterConfig;
using Stats = mcl_3dl::StaticObstacleFilterStats;

static void require(bool ok, const std::string& message)
{
  if (!ok) {throw std::runtime_error(message);}
}
static Cloud ground(double offset = 0.0, double sx = 0.0, double sy = 0.0)
{
  Cloud cloud;
  for (int i = -20; i <= 70; ++i) {
    for (int j = -12; j <= 12; ++j) {
      const double x = i * .1, y = j * .1;
      cloud.push_back(pcl::PointXYZ(x, y, offset + sx*x + sy*y));
    }
  }
  return cloud;
}
static Cloud object(double x, double low, double high, double offset = 0.0,
                    double sx = 0.0, double sy = 0.0)
{
  Cloud cloud;
  for (int i = 0; i <= 4; ++i) {
    for (int j = 0; j <= 4; ++j) {
      for (double h = low; h < high + .001; h += .04) {
        const double px = x + i*.05, py = -.1 + j*.05;
        cloud.push_back(pcl::PointXYZ(px, py, offset + sx*px + sy*py + h));
      }
    }
  }
  return cloud;
}
static Cloud filter(const Cloud& map, const Cloud& floor, Stats& stats, Config config = {})
{
  return mcl_3dl::filterStaticObstacles(map, floor, config, stats);
}
static void testOutliers()
{
  mcl_3dl::StaticOutlierFilterConfig config;
  mcl_3dl::StaticOutlierFilterStats stats;
  auto structure = object(2., .06, .82);
  structure.header.frame_id = "map";
  auto input = structure;
  input.push_back(pcl::PointXYZ(5., 1., .4));
  input.push_back(pcl::PointXYZ(5.06, 1., .42));
  for (int i = 0; i < 100; ++i) {input.push_back(pcl::PointXYZ(6., 1., 1.2));}
  auto result = mcl_3dl::filterStaticOutliers(input, config, stats);
  require(result.size() == structure.size(), "isolated clusters or repeated returns remained");
  require(stats.removed_points == 102 && stats.removed_regions == 2,
          "outlier support counted duplicate samples");
  require(result.header.frame_id == "map" && input.size() == structure.size()+102,
          "outlier filtering changed the input or frame");
  for (std::size_t i = 0; i < result.size(); ++i) {
    require(result[i].x == structure[i].x && result[i].y == structure[i].y &&
            result[i].z == structure[i].z, "retained structure was resampled or eroded");
  }
  std::cout << "PASS outliers removed, duplicate support rejected, original obstacle samples retained\n";

  Cloud post;
  for (const double z : {.1, .3, .5, .7}) {post.push_back(pcl::PointXYZ(-.23, -.17, z));}
  require(mcl_3dl::filterStaticOutliers(post, config, stats).size() == post.size(),
          "thin post with fewer than five voxels was erased");
  post.clear();
  for (const double z : {-.8, -.4, 0.0}) {post.push_back(pcl::PointXYZ(-.23, -.17, z));}
  require(mcl_3dl::filterStaticOutliers(post, config, stats).size() == post.size(),
          "vertical scan gaps or negative coordinates erased a thin post");
  std::cout << "PASS thin posts and vertically separated scan returns protected\n";

  Cloud corner;
  for (int a = 0; a < 5; ++a) {
    for (int z = 0; z < 6; ++z) {
      corner.push_back(pcl::PointXYZ(0., a*.1, z*.1));
      corner.push_back(pcl::PointXYZ(a*.1, 0., z*.1));
    }
  }
  require(mcl_3dl::filterStaticOutliers(corner, config, stats).size() == corner.size(),
          "wall-corner boundary points were eroded");
  std::cout << "PASS wall corners retained completely\n";

  auto canopy = object(0., 3., 3.2);
  input = canopy;
  input.push_back(pcl::PointXYZ(.1, 0., .35));
  require(mcl_3dl::filterStaticOutliers(input, config, stats).size() == canopy.size(),
          "distant ceiling falsely supported a floating point");
  input.clear();
  input.push_back(pcl::PointXYZ(0., 0., .35));
  input.push_back(pcl::PointXYZ(0., 0., 2.35));
  require(mcl_3dl::filterStaticOutliers(input, config, stats).empty(),
          "different floors falsely supplied vertical support");
  std::cout << "PASS distant ceilings and other floors do not protect isolated noise\n";

  require(mcl_3dl::filterStaticOutliers(Cloud{}, config, stats).empty(), "empty outlier input");
  input.clear();
  input.push_back(pcl::PointXYZ(0., 0., .4));
  input.push_back(pcl::PointXYZ(0., 0., std::numeric_limits<float>::quiet_NaN()));
  require(mcl_3dl::filterStaticOutliers(input, config, stats).empty() && stats.invalid_points == 1,
          "nonfinite outlier input");
  config.vertical_support_max_gap = .1;
  bool rejected = false;
  try {mcl_3dl::filterStaticOutliers(input, config, stats);}
  catch (const std::invalid_argument&) {rejected = true;}
  require(rejected, "invalid outlier configuration accepted");
  std::cout << "PASS outlier empty/nonfinite input and configuration validation\n";
}
int main(int argc, char** argv)
{
  try {
    Stats stats;
    const auto flat = ground();
    auto low = object(0., .06, .14);
    auto tall = object(2., .06, .82);
    auto map = low;
    map += tall;
    map.push_back(pcl::PointXYZ(-1., 0., .01));
    auto out = filter(map, flat, stats);
    require(out.size() == tall.size(), "isolated low region removed; complete tall region retained");
    require(stats.low_regions_removed == 1 && stats.ground_points_removed == 1,
            "low region and residual ground statistics");
    require(map.size() == low.size()+tall.size()+1, "input map was modified");
    std::cout << "PASS low regions removed and tall obstacle bottom preserved\n";

    for (const double offset : {-1.7, 2.3}) {
      const double sx = .3, sy = -.12;
      map = object(.2,.06,.14,offset,sx,sy);
      const auto slope_tall = object(2.,.06,.82,offset,sx,sy);
      map += slope_tall;
      out = filter(map, ground(offset,sx,sy), stats);
      require(out.size() == slope_tall.size(), "sloped/translated ground height estimate");
    }
    std::cout << "PASS slopes and nonzero map elevations\n";

    auto noisy_ground = flat;
    for (std::size_t i = 0; i < noisy_ground.size(); ++i) {
      noisy_ground[i].z += static_cast<float>((static_cast<int>(i * 17 % 11) - 5) * .012);
    }
    map = low;
    map += tall;
    out = filter(map, noisy_ground, stats);
    require(out.size() == tall.size(), "moderate ground-map noise prevented region classification");
    std::cout << "PASS ground-map height noise\n";

    map = object(0., .06,.14);
    map += object(0., .7,.82);
    out = filter(map,flat,stats);
    require(out.size()==map.size(), "scan gap caused tall obstacle bottom to be removed");
    std::cout << "PASS vertical pieces with scan gaps retain their bottom\n";

    map = low;
    const auto ceiling = object(0., 2.8, 2.92);
    map += ceiling;
    require(filter(map, flat, stats).size() == ceiling.size(),
            "low obstacle was associated with a distant overhead surface");
    std::cout << "PASS low obstacles below a distant overhead surface\n";

    map = object(-.55,.06,.14);
    map += object(-.55,.7,.82);
    require(filter(map,flat,stats).size()==map.size(), "negative XY column association");
    std::cout << "PASS negative map coordinates\n";

    auto floors=flat;
    floors+=ground(2.);
    map=low;
    map+=object(0.,.06,.14,2.);
    require(filter(map,floors,stats).empty(), "different floors were mixed");
    std::cout << "PASS multiple floors classified independently\n";

    map=object(.2,.19,.19);
    require(filter(map,flat,stats).size()==map.size(), "uncertain threshold band was removed");
    map=object(.2,.22,.22);
    require(filter(map,flat,stats).size()==map.size(), "above-threshold region removed");
    std::cout << "PASS height margin and above-threshold obstacles\n";

    require(filter(low,Cloud{},stats).size()==low.size(), "missing ground erased obstacle");
    require(stats.unsupported_points==low.size(), "missing ground accounting");
    Cloud sparse_ground;
    sparse_ground.push_back(pcl::PointXYZ(0,0,0));
    require(filter(low,sparse_ground,stats).size()==low.size(), "sparse ground erased obstacle");
    std::cout << "PASS missing/sparse ground conservatively retained\n";

    Cloud sparse;
    sparse.push_back(pcl::PointXYZ(0,0,.1));
    require(filter(sparse,flat,stats).size()==1, "sparse region removed");
    Config sparse_map;
    sparse_map.min_cluster_points = 1;
    require(filter(sparse,flat,stats,sparse_map).empty(),
            "X30 sparse low sample retained despite reliable ground");
    sparse[0].z = .35f;
    require(filter(sparse,flat,stats,sparse_map).size()==1,
            "X30 sparse tall sample erased");
    sparse[0].z = .1f;
    require(filter(sparse,Cloud{},stats,sparse_map).size()==1,
            "X30 sparse sample without ground erased");
    std::cout << "PASS X30 sparse-map filtering preserves tall/unsupported samples\n";
    map=object(0.,.06,.14);
    map+=object(.35,.06,.82);
    require(filter(map,flat,stats).size()==map.size(), "low region attached to wall removed");
    std::cout << "PASS sparse regions and low regions connected to tall obstacles retained\n";

    require(filter(Cloud{},flat,stats).empty(), "empty input");
    Cloud floor_only;
    for (int i=0;i<10;++i) {floor_only.push_back(pcl::PointXYZ(i*.05,0,.01));}
    require(filter(floor_only,flat,stats).empty(), "floor-only map not cleared");
    require(filter(low,flat,stats).empty(), "all-low map not cleared");
    std::cout << "PASS empty, floor-only and all-low maps\n";

    map=object(0.,.06,.14);
    map.push_back(pcl::PointXYZ(5,0,std::numeric_limits<float>::quiet_NaN()));
    require(filter(map,flat,stats).empty() && stats.invalid_points==1, "NaN handling");
    auto below=object(0.,-.25,-.21);
    require(filter(below,flat,stats).size()==below.size(), "unsupported below-ground points erased");
    std::cout << "PASS nonfinite points and ambiguous below-ground observations\n";

    Config bad;
    bad.height_margin=.2;
    bool rejected=false;
    try {filter(low,flat,stats,bad);} catch(const std::invalid_argument&) {rejected=true;}
    require(rejected,"invalid configuration accepted");
    std::cout << "PASS invalid parameter rejection\n";

    testOutliers();
    std::cout << "All static obstacle filter regressions passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
