#include "offline_slam/scan_matcher.hpp"

#include <cmath>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

namespace offline_slam
{

ScanMatcher::ScanMatcher(const ScanMatcherParams & params, const Pose & initial_pose)
: params_(params), ndt_(makeNdt(params.ndt)), current_pose_(initial_pose),
  previous_position_(initial_pose.position)
{
}

Cloud::Ptr ScanMatcher::cropRange(const Cloud::ConstPtr & cloud) const
{
  // use_min_max_filter と同じ（LiDAR からの水平距離。両端は含まない）
  Cloud::Ptr out(new Cloud);
  for (const auto & p : cloud->points) {
    const double r = std::sqrt(std::pow(p.x, 2.0) + std::pow(p.y, 2.0));
    if (params_.scan_min_range < r && r < params_.scan_max_range) {out->push_back(p);}
  }
  return out;
}

Cloud::Ptr ScanMatcher::voxel(const Cloud::ConstPtr & cloud, double leaf) const
{
  Cloud::Ptr out(new Cloud);
  pcl::VoxelGrid<Point> voxel_grid;
  const float l = static_cast<float>(leaf);
  voxel_grid.setLeafSize(l, l, l);
  voxel_grid.setInputCloud(cloud);
  voxel_grid.filter(*out);
  return out;
}

void ScanMatcher::addFirstSubmap(
  const Cloud::ConstPtr & cropped, std::size_t cloud_index, int64_t stamp_ns)
{
  // 最初の点群：間引いて初期姿勢で map に移し、位置合わせの相手と部分地図 0 にする
  Cloud::Ptr cloud = voxel(cropped, params_.vg_size_for_map);
  initial_cloud_received_ = true;

  Cloud::Ptr transformed(new Cloud);
  pcl::transformPointCloud(*cloud, *transformed, current_pose_.matrixf());
  ndt_->setInputTarget(transformed);

  Submap submap;
  submap.pose = current_pose_;
  submap.cloud = cloud;
  submap.distance = 0.0;
  submap.cloud_index = cloud_index;
  submap.stamp_ns = stamp_ns;
  submaps_.push_back(submap);
}

ScanMatcher::Result ScanMatcher::process(
  const Cloud::ConstPtr & cloud, std::size_t cloud_index, int64_t stamp_ns)
{
  Cloud::Ptr cropped = cropRange(cloud);
  if (!initial_cloud_received_) {addFirstSubmap(cropped, cloud_index, stamp_ns);}

  // receiveCloud：間引いて、前の解を初期値に合わせる
  Cloud::Ptr filtered = voxel(cropped, params_.vg_size_for_input);
  ndt_->setInputSource(filtered);
  const Eigen::Matrix4f sim_trans = current_pose_.matrixf();
  Cloud output;
  ndt_->align(output, sim_trans);
  const Eigen::Matrix4f final_transformation = ndt_->getFinalTransformation();

  // publishMapAndPose
  Result result;
  result.pose = Pose::fromMatrix(final_transformation);
  result.converged = ndt_->hasConverged();
  result.iterations = ndt_->getFinalNumIteration();
  current_pose_ = result.pose;

  const double trans = (result.pose.position - previous_position_).norm();
  if (trans >= params_.trans_for_mapupdate) {
    previous_position_ = result.pose.position;
    updateMap(cropped, final_transformation, result.pose, trans, cloud_index, stamp_ns);
    result.submap_added = true;
  }
  return result;
}

void ScanMatcher::updateMap(
  const Cloud::ConstPtr & cropped, const Eigen::Matrix4f & final_transformation,
  const Pose & pose, double trans, std::size_t cloud_index, int64_t stamp_ns)
{
  Cloud::Ptr filtered = voxel(cropped, params_.vg_size_for_map);
  Cloud::Ptr transformed(new Cloud);
  pcl::transformPointCloud(*filtered, *transformed, final_transformation);

  // 位置合わせの相手：この点群と直前の num_targeted_cloud - 1 個の部分地図
  Cloud::Ptr targeted(new Cloud);
  *targeted += *transformed;
  const int num_submaps = static_cast<int>(submaps_.size());
  for (int i = 0; i < params_.num_targeted_cloud - 1; i++) {
    if (num_submaps - 1 - i < 0) {continue;}
    const Submap & s = submaps_[num_submaps - 1 - i];
    Cloud tmp;
    pcl::transformPointCloud(*s.cloud, tmp, s.pose.isometry().matrix());
    *targeted += tmp;
  }

  latest_distance_ += trans;
  Submap submap;
  submap.pose = pose;
  submap.cloud = filtered;
  submap.distance = latest_distance_;
  submap.cloud_index = cloud_index;
  submap.stamp_ns = stamp_ns;
  submaps_.push_back(submap);

  // 走行中は別のスレッドが終わった後の点群から使う。オフラインではすぐに使う
  ndt_->setInputTarget(targeted);
}

}  // namespace offline_slam
