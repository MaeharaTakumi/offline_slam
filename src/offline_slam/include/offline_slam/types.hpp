#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace offline_slam
{

using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;

// 姿勢（map → LiDAR）。lidarslam_ros2 が geometry_msgs/Pose で持つのと同じく、位置と四元数を double で持つ
struct Pose
{
  Eigen::Vector3d position {Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation {Eigen::Quaterniond::Identity()};

  // tf2::fromMsg(Pose, Affine3d) と同じ（四元数は正規化しない）
  Eigen::Isometry3d isometry() const
  {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.translate(position);
    t.rotate(orientation);
    return t;
  }

  // 四元数を正規化した姿勢（ループ閉じ込みありの姿勢の計算に使う。S_i^-1 P_k が単位行列にちょうどなるように）
  Eigen::Isometry3d isometryNormalized() const
  {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.translate(position);
    t.rotate(orientation.normalized());
    return t;
  }

  // scan_matcher の getTransformation と同じ（double の行列を float にする）
  Eigen::Matrix4f matrixf() const {return isometry().matrix().cast<float>();}

  // scan_matcher の publishMapAndPose と同じ（float の行列から位置と四元数を double で作る）
  static Pose fromMatrix(const Eigen::Matrix4f & m)
  {
    Pose p;
    p.position = m.block<3, 1>(0, 3).cast<double>();
    const Eigen::Matrix3d rot = m.block<3, 3>(0, 0).cast<double>();
    p.orientation = Eigen::Quaterniond(rot);
    return p;
  }

  // tf2::toMsg(Affine3d) と同じ
  static Pose fromIsometry(const Eigen::Isometry3d & t)
  {
    Pose p;
    p.position = t.translation();
    p.orientation = Eigen::Quaterniond(t.linear());
    return p;
  }
};

// 部分地図（lidarslam_msgs/SubMap と同じ中身）。点群は LiDAR の座標のまま、姿勢で map に置く
struct Submap
{
  Pose pose;                  // 作ったときの姿勢 S_i（ループ閉じ込み前）
  Cloud::Ptr cloud;           // vg_size_for_map で間引いた点群（LiDAR の座標）
  double distance {0.0};      // 部分地図を足したときの移動量の和（ループの候補を選ぶのに使う）
  std::size_t cloud_index {0};  // この部分地図を作った点群の番号
  int64_t stamp_ns {0};
};

}  // namespace offline_slam
