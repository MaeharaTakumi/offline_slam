#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Geometry>

#include "offline_slam/types.hpp"

namespace offline_slam
{

// ループ閉じ込みなしの姿勢をたどった、各点群までの進んだ距離 d_k（d_0 = 0）
std::vector<double> travelledDistances(const std::vector<Pose> & raw);

// 2 つの姿勢を s（0〜1）で補間する（位置は線形、回転は slerp）
Pose interpolatePose(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b, double s);

// ループ閉じ込みありの姿勢。部分地図の補正を点群の姿勢に配る（計画の 5.5）：
//   D_i <= d_k < D_{i+1} の点群は s = (d_k - D_i) / (D_{i+1} - D_i) で
//   A = S_i' S_i^-1 P_k と B = S_{i+1}' S_{i+1}^-1 P_k を補間する。最後の部分地図より後は A。
// raw：P_k、submap_cloud_index：部分地図 i を作った点群の番号 k_i（増える順）、before：S_i（四元数を正規化したもの）、after：S_i'。
// P_k は四元数を正規化して使う（部分地図を作った点群は S_i^-1 P_k が単位行列になり、姿勢が S_i' に一致する）
std::vector<Pose> correctPoses(
  const std::vector<Pose> & raw,
  const std::vector<std::size_t> & submap_cloud_index,
  const std::vector<Eigen::Isometry3d> & before,
  const std::vector<Eigen::Isometry3d> & after);

}  // namespace offline_slam
