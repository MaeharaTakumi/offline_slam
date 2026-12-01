#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <pcl/filters/voxel_grid.h>

#include "offline_slam/config.hpp"
#include "offline_slam/ndt.hpp"
#include "offline_slam/types.hpp"

namespace offline_slam
{

struct LoopEdge
{
  int from {0};               // 候補の部分地図（前に通った方）
  int to {0};                 // 新しい部分地図
  Eigen::Isometry3d relative_pose {Eigen::Isometry3d::Identity()};
  double score {0.0};
};

// ループを探した 1 回の結果（ログに書く）
struct LoopSearch
{
  int latest {0};
  int candidate {0};
  double distance_gap {0.0};  // 部分地図の移動量の差 [m]
  double range {0.0};         // 部分地図の間の距離 [m]
  double score {0.0};
  bool accepted {false};
};

// lidarslam_ros2 の graph_based_slam（GraphBasedSlamComponent）のループ閉じ込みと最適化を写したもの。
// 走行中との違い：部分地図を足すたびに探す（壁時計の 3 秒ごとではない）、最適化は最後に 1 回だけ。
class LoopClosure
{
public:
  explicit LoopClosure(const LoopClosureParams & params);

  // 最新の部分地図（submaps の最後）でループを探す。候補が無ければ nullopt
  std::optional<LoopSearch> search(const std::vector<Submap> & submaps);

  const std::vector<LoopEdge> & edges() const {return loop_edges_;}

  // 姿勢グラフを g2o で最適化し、部分地図の姿勢 S_i' を返す（doPoseAdjustment と同じ）。
  // ループの辺が 1 つも無ければ最適化せず S_i' = S_i。どちらもグラフを g2o_path に書く
  std::vector<Eigen::Isometry3d> optimize(
    const std::vector<Submap> & submaps, const std::string & g2o_path) const;

private:
  LoopClosureParams params_;
  std::shared_ptr<Ndt> ndt_;
  pcl::VoxelGrid<Point> voxelgrid_;
  std::vector<LoopEdge> loop_edges_;
};

}  // namespace offline_slam
