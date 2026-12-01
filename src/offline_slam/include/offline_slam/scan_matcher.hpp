#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "offline_slam/config.hpp"
#include "offline_slam/ndt.hpp"
#include "offline_slam/types.hpp"

namespace offline_slam
{

// lidarslam_ros2 の scan_matcher（ScanMatcherComponent）の位置合わせと部分地図を写したもの。
// 走行中との違い：各点群の初期値は前の解（use_tf_init_guess・use_odom・use_imu は無い）、
// 部分地図はすぐに位置合わせの相手に入れる（別のスレッドを待たない）。
class ScanMatcher
{
public:
  ScanMatcher(const ScanMatcherParams & params, const Pose & initial_pose);

  struct Result
  {
    Pose pose;                 // 位置合わせの解 P_k（map → LiDAR）
    bool submap_added {false};  // この点群で部分地図を足したか
    bool converged {false};
    int iterations {0};
  };

  // 点群（LiDAR の座標）を 1 つ処理する。最初の点群のときは先に部分地図 0 を作る（走行中と同じ）
  Result process(const Cloud::ConstPtr & cloud, std::size_t cloud_index, int64_t stamp_ns);

  const std::vector<Submap> & submaps() const {return submaps_;}

private:
  Cloud::Ptr cropRange(const Cloud::ConstPtr & cloud) const;
  Cloud::Ptr voxel(const Cloud::ConstPtr & cloud, double leaf) const;
  void addFirstSubmap(const Cloud::ConstPtr & cropped, std::size_t cloud_index, int64_t stamp_ns);
  void updateMap(
    const Cloud::ConstPtr & cropped, const Eigen::Matrix4f & final_transformation,
    const Pose & pose, double trans, std::size_t cloud_index, int64_t stamp_ns);

  ScanMatcherParams params_;
  std::shared_ptr<Ndt> ndt_;
  Pose current_pose_;
  Eigen::Vector3d previous_position_;
  double latest_distance_ {0.0};
  bool initial_cloud_received_ {false};
  std::vector<Submap> submaps_;
};

}  // namespace offline_slam
