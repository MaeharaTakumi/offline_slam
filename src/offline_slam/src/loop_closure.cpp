#include "offline_slam/loop_closure.hpp"

#include <limits>

#include <pcl/common/transforms.h>

#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/eigen/linear_solver_eigen.h>
#include <g2o/types/slam3d/edge_se3.h>
#include <g2o/types/slam3d/vertex_se3.h>

namespace offline_slam
{

LoopClosure::LoopClosure(const LoopClosureParams & params)
: params_(params), ndt_(makeNdt(params.ndt))
{
  const float l = static_cast<float>(params_.voxel_leaf_size);
  voxelgrid_.setLeafSize(l, l, l);
}

std::optional<LoopSearch> LoopClosure::search(const std::vector<Submap> & submaps)
{
  const int num_submaps = static_cast<int>(submaps.size());
  if (num_submaps == 0) {return std::nullopt;}
  const Submap & latest = submaps[num_submaps - 1];
  const double latest_moving_distance = latest.distance;
  const Eigen::Vector3d latest_pos = latest.pose.position;

  // 候補：distance_loop_closure 以上前に通った部分地図のうち range_of_searching_loop_closure 以内で一番近いもの
  bool is_candidate = false;
  int id_min = 0;
  double min_dist = std::numeric_limits<double>::max();
  for (int i = 0; i < num_submaps; i++) {
    const Submap & s = submaps[i];
    const double dist = (latest_pos - s.pose.position).norm();
    if (latest_moving_distance - s.distance > params_.distance_loop_closure &&
      dist < params_.range_of_searching_loop_closure)
    {
      is_candidate = true;
      if (dist < min_dist) {
        id_min = i;
        min_dist = dist;
      }
    }
  }
  if (!is_candidate) {return std::nullopt;}

  // 新しい部分地図を map の座標で
  const Eigen::Isometry3d latest_affine = latest.pose.isometry();
  Cloud::Ptr transformed_latest(new Cloud);
  pcl::transformPointCloud(*latest.cloud, *transformed_latest, latest_affine.matrix().cast<float>());
  ndt_->setInputSource(transformed_latest);

  // 候補と前後 search_submap_num 個の部分地図を map の座標で重ねて間引く
  Cloud::Ptr submap_clouds(new Cloud);
  for (int j = 0; j <= 2 * params_.search_submap_num; ++j) {
    const int k = id_min + j - params_.search_submap_num;
    if (k < 0 || k >= num_submaps) {continue;}
    const Submap & near = submaps[k];
    Cloud tmp;
    pcl::transformPointCloud(*near.cloud, tmp, near.pose.isometry().matrix().cast<float>());
    *submap_clouds += tmp;
  }
  Cloud::Ptr filtered(new Cloud);
  voxelgrid_.setInputCloud(submap_clouds);
  voxelgrid_.filter(*filtered);
  ndt_->setInputTarget(filtered);

  Cloud output;
  ndt_->align(output);
  const double fitness_score = ndt_->getFitnessScore();

  LoopSearch result;
  result.latest = num_submaps - 1;
  result.candidate = id_min;
  result.distance_gap = latest_moving_distance - submaps[id_min].distance;
  result.range = min_dist;
  result.score = fitness_score;
  result.accepted = fitness_score < params_.threshold_loop_closure_score;

  if (result.accepted) {
    const Eigen::Isometry3d from = submaps[id_min].pose.isometry();
    const Eigen::Isometry3d to = Eigen::Isometry3d(
      ndt_->getFinalTransformation().cast<double>() * latest_affine.matrix());
    LoopEdge edge;
    edge.from = id_min;
    edge.to = num_submaps - 1;
    edge.relative_pose = from.inverse() * to;
    edge.score = fitness_score;
    loop_edges_.push_back(edge);
  }
  return result;
}

std::vector<Eigen::Isometry3d> LoopClosure::optimize(
  const std::vector<Submap> & submaps, const std::string & g2o_path) const
{
  g2o::SparseOptimizer optimizer;
  optimizer.setVerbose(false);
  std::unique_ptr<g2o::BlockSolver_6_3::LinearSolverType> linear_solver =
    g2o::make_unique<g2o::LinearSolverEigen<g2o::BlockSolver_6_3::PoseMatrixType>>();
  g2o::OptimizationAlgorithmLevenberg * solver = new g2o::OptimizationAlgorithmLevenberg(
    g2o::make_unique<g2o::BlockSolver_6_3>(std::move(linear_solver)));
  optimizer.setAlgorithm(solver);

  // 頂点は部分地図ごと（部分地図 0 は固定）。辺は直前の num_adjacent_pose_cnstraints 個との相対姿勢
  // （graph_based_slam と同じく i > num_adjacent_pose_cnstraints の部分地図だけに付ける）とループの辺。情報行列は単位行列
  const int n = params_.num_adjacent_pose_cnstraints;
  const int submaps_size = static_cast<int>(submaps.size());
  const Eigen::Matrix<double, 6, 6> info_mat = Eigen::Matrix<double, 6, 6>::Identity();
  for (int i = 0; i < submaps_size; i++) {
    const Eigen::Isometry3d pose = submaps[i].pose.isometry();
    auto * vertex_se3 = new g2o::VertexSE3();
    vertex_se3->setId(i);
    vertex_se3->setEstimate(pose);
    if (i == 0) {vertex_se3->setFixed(true);}
    optimizer.addVertex(vertex_se3);

    if (i > n) {
      for (int j = 0; j < n; j++) {
        const Eigen::Isometry3d pre_pose = submaps[i - n + j].pose.isometry();
        auto * edge_se3 = new g2o::EdgeSE3();
        edge_se3->setMeasurement(pre_pose.inverse() * pose);
        edge_se3->setInformation(info_mat);
        edge_se3->vertices()[0] = optimizer.vertex(i - n + j);
        edge_se3->vertices()[1] = optimizer.vertex(i);
        optimizer.addEdge(edge_se3);
      }
    }
  }
  for (const auto & loop_edge : loop_edges_) {
    auto * edge_se3 = new g2o::EdgeSE3();
    edge_se3->setMeasurement(loop_edge.relative_pose);
    edge_se3->setInformation(info_mat);
    edge_se3->vertices()[0] = optimizer.vertex(loop_edge.from);
    edge_se3->vertices()[1] = optimizer.vertex(loop_edge.to);
    optimizer.addEdge(edge_se3);
  }

  if (!loop_edges_.empty()) {
    optimizer.initializeOptimization();
    optimizer.optimize(params_.optimize_iterations);
  }
  optimizer.save(g2o_path.c_str());

  std::vector<Eigen::Isometry3d> optimized;
  optimized.reserve(submaps_size);
  for (int i = 0; i < submaps_size; i++) {
    const auto * v = static_cast<const g2o::VertexSE3 *>(optimizer.vertex(i));
    optimized.push_back(v->estimate());
  }
  return optimized;
}

}  // namespace offline_slam
