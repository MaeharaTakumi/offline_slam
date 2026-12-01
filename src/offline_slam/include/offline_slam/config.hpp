#pragma once

#include <string>

#include "offline_slam/types.hpp"

namespace offline_slam
{

struct NdtParams
{
  double resolution {0.0};
  int num_threads {1};
  double transformation_epsilon {0.01};
  int max_iterations {35};
};

struct ScanMatcherParams
{
  NdtParams ndt;
  double vg_size_for_input {0.5};
  double vg_size_for_map {0.1};
  double scan_min_range {1.0};
  double scan_max_range {200.0};
  double trans_for_mapupdate {1.5};
  int num_targeted_cloud {20};
};

struct LoopClosureParams
{
  NdtParams ndt;
  double voxel_leaf_size {0.1};
  double threshold_loop_closure_score {0.7};
  double distance_loop_closure {100.0};
  double range_of_searching_loop_closure {20.0};
  int search_submap_num {2};
  int num_adjacent_pose_cnstraints {5};
  int optimize_iterations {10};
};

struct Config
{
  std::string input_point_cloud;
  std::string output_point_cloud;
  std::string output_pose_raw;
  std::string output_pose_loop;
  std::string map_frame_id;
  Pose initial_pose;
  double time_range_start {0.0};     // 最初の点群の stamp からの秒
  double time_range_duration {0.0};  // 0 なら最後まで
  ScanMatcherParams scan_matcher;
  LoopClosureParams loop_closure;
};

// yaml を読む。項目が無い・型が違うときは std::runtime_error（項目の名前を入れる）
Config loadConfig(const std::string & path);

}  // namespace offline_slam
