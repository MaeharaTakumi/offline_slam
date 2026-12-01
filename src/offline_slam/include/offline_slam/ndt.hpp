#pragma once

#include <memory>

#include <pclomp/ndt_omp.h>

#include "offline_slam/config.hpp"
#include "offline_slam/types.hpp"

namespace offline_slam
{

using Ndt = pclomp::NormalDistributionsTransform<Point, Point>;

// lidarslam_ros2 の scan_matcher・graph_based_slam と同じ設定の NDT（ndt_omp、近傍の探し方 DIRECT7）
std::shared_ptr<Ndt> makeNdt(const NdtParams & params);

}  // namespace offline_slam
