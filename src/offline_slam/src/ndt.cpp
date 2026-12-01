// ndt_omp のテンプレートの中身はこのファイルだけで実体化する（ndt_omp_ros2 の src/pclomp/*.cpp と同じ）
#include "offline_slam/ndt.hpp"

#include <pclomp/ndt_omp_impl.hpp>
#include <pclomp/voxel_grid_covariance_omp.h>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>

template class pclomp::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI>;
template class pclomp::VoxelGridCovariance<pcl::PointXYZI>;

namespace offline_slam
{

std::shared_ptr<Ndt> makeNdt(const NdtParams & params)
{
  auto ndt = std::make_shared<Ndt>();
  ndt->setMaximumIterations(params.max_iterations);
  ndt->setResolution(params.resolution);
  ndt->setTransformationEpsilon(params.transformation_epsilon);
  ndt->setNeighborhoodSearchMethod(pclomp::DIRECT7);
  ndt->setNumThreads(params.num_threads);
  return ndt;
}

}  // namespace offline_slam
